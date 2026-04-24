"""ROS 2 node wrapping the lane_processing pipeline.

Subscribes to an image topic, runs ``detect_lane`` once per frame, smooths the
result with an EMA + streak-based hysteresis, and publishes:

    /perception/lane_offset            std_msgs/Float32
    /perception/lane_heading_error     std_msgs/Float32
    /perception/lane_preview_offset    std_msgs/Float32
    /perception/lane_tracking_valid    std_msgs/Bool
    /perception/lane_state             std_msgs/String
    /perception/lane_debug/overlay     sensor_msgs/Image  (if publish_debug_images)
    /perception/lane_debug/mask        sensor_msgs/Image  (if publish_debug_images)
    /perception/lane_debug/source      sensor_msgs/Image  (if publish_debug_images)
"""

from typing import Optional

import cv2
import numpy as np

try:
    from cv_bridge import CvBridge, CvBridgeError
except Exception as exc:  # pragma: no cover - environment compatibility guard
    raise RuntimeError(
        'Failed to import cv_bridge. ROS Humble cv_bridge requires '
        'NumPy < 2. Downgrade numpy with: '
        'python3 -m pip install --user --upgrade "numpy<2"'
    ) from exc

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, String

from smart_car_lane.lane_processing import (
    LANE_STATE_DOUBLE,
    LANE_STATE_LOST,
    LaneDetectionConfig,
    LaneDetectionResult,
    build_lane_mask,
    detect_lane,
    smooth_value,
    update_tracking_stability,
)


class LaneDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__('lane_detector_node')

        # Topics.
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('lane_offset_topic', '/perception/lane_offset')
        self.declare_parameter(
            'lane_heading_topic', '/perception/lane_heading_error'
        )
        self.declare_parameter(
            'lane_preview_topic', '/perception/lane_preview_offset'
        )
        self.declare_parameter(
            'lane_tracking_valid_topic', '/perception/lane_tracking_valid'
        )
        self.declare_parameter('lane_state_topic', '/perception/lane_state')
        self.declare_parameter(
            'debug_overlay_topic', '/perception/lane_debug/overlay'
        )
        self.declare_parameter(
            'debug_mask_topic', '/perception/lane_debug/mask'
        )
        self.declare_parameter(
            'debug_source_topic', '/perception/lane_debug/source'
        )

        # Detection pipeline.
        self.declare_parameter('roi_start_ratio', 0.40)
        self.declare_parameter('lane_color_mode', 'white')
        self.declare_parameter('white_percentile', 92.0)
        self.declare_parameter('lightness_threshold', 90)
        self.declare_parameter('grayscale_threshold', 90)
        self.declare_parameter('saturation_threshold', 140)
        self.declare_parameter('white_adaptive_block_size', 51)
        self.declare_parameter('white_adaptive_c', -15)
        self.declare_parameter('white_dark_floor', 60)
        self.declare_parameter('yellow_hue_min', 12)
        self.declare_parameter('yellow_hue_max', 38)
        self.declare_parameter('yellow_lightness_threshold', 55)
        self.declare_parameter('yellow_saturation_threshold', 35)
        self.declare_parameter('blur_kernel_size', 5)
        self.declare_parameter('morphology_kernel_size', 5)
        self.declare_parameter('min_component_aspect_ratio', 2.5)
        self.declare_parameter('min_component_area_px', 30)
        self.declare_parameter('scan_row_count', 16)
        self.declare_parameter('min_row_run_length_px', 3)
        self.declare_parameter('max_row_run_length_ratio', 0.35)
        self.declare_parameter('min_lane_width_ratio', 0.18)
        self.declare_parameter('max_lane_width_ratio', 0.95)
        self.declare_parameter('initial_lane_width_ratio', 0.22)
        self.declare_parameter('min_pair_row_count', 2)
        self.declare_parameter('allow_single_marker_tracking', True)

        # Smoothing / tracking stability.
        self.declare_parameter('offset_smoothing_alpha', 0.35)
        self.declare_parameter('heading_smoothing_alpha', 0.25)
        self.declare_parameter('preview_smoothing_alpha', 0.30)
        self.declare_parameter('lane_width_update_alpha', 0.20)
        self.declare_parameter('lane_center_update_alpha', 0.30)
        self.declare_parameter('min_tracking_valid_streak', 2)
        self.declare_parameter('max_tracking_hold_frames', 6)

        # Debug.
        self.declare_parameter('publish_debug_images', False)

        # Legacy parameters accepted (so old launch files keep working) but
        # intentionally unused by the simplified pipeline.
        self.declare_parameter('allow_locked_single_marker_recovery', False)
        self.declare_parameter('max_lane_center_jump_ratio', 0.0)
        self.declare_parameter('max_lane_width_error_ratio', 0.0)
        self.declare_parameter('max_marker_jump_ratio', 0.0)

        def _get_str(name: str) -> str:
            return (
                self.get_parameter(name).get_parameter_value().string_value
            )

        def _get_float(name: str) -> float:
            return (
                self.get_parameter(name).get_parameter_value().double_value
            )

        def _get_int(name: str) -> int:
            return (
                self.get_parameter(name).get_parameter_value().integer_value
            )

        def _get_bool(name: str) -> bool:
            return self.get_parameter(name).get_parameter_value().bool_value

        image_topic = _get_str('image_topic')
        lane_offset_topic = _get_str('lane_offset_topic')
        lane_heading_topic = _get_str('lane_heading_topic')
        lane_preview_topic = _get_str('lane_preview_topic')
        lane_tracking_valid_topic = _get_str('lane_tracking_valid_topic')
        lane_state_topic = _get_str('lane_state_topic')
        debug_overlay_topic = _get_str('debug_overlay_topic')
        debug_mask_topic = _get_str('debug_mask_topic')
        debug_source_topic = _get_str('debug_source_topic')

        self.detection_config = LaneDetectionConfig(
            roi_start_ratio=_get_float('roi_start_ratio'),
            lane_color_mode=_get_str('lane_color_mode'),
            white_percentile=_get_float('white_percentile'),
            lightness_threshold=_get_int('lightness_threshold'),
            grayscale_threshold=_get_int('grayscale_threshold'),
            saturation_threshold=_get_int('saturation_threshold'),
            white_adaptive_block_size=_get_int(
                'white_adaptive_block_size'
            ),
            white_adaptive_c=_get_int('white_adaptive_c'),
            white_dark_floor=_get_int('white_dark_floor'),
            yellow_hue_min=_get_int('yellow_hue_min'),
            yellow_hue_max=_get_int('yellow_hue_max'),
            yellow_lightness_threshold=_get_int('yellow_lightness_threshold'),
            yellow_saturation_threshold=_get_int('yellow_saturation_threshold'),
            blur_kernel_size=_get_int('blur_kernel_size'),
            morphology_kernel_size=_get_int('morphology_kernel_size'),
            min_component_aspect_ratio=_get_float(
                'min_component_aspect_ratio'
            ),
            min_component_area_px=_get_int('min_component_area_px'),
            scan_row_count=_get_int('scan_row_count'),
            min_row_run_length_px=_get_int('min_row_run_length_px'),
            max_row_run_length_ratio=_get_float('max_row_run_length_ratio'),
            min_lane_width_ratio=_get_float('min_lane_width_ratio'),
            max_lane_width_ratio=_get_float('max_lane_width_ratio'),
            initial_lane_width_ratio=_get_float('initial_lane_width_ratio'),
            min_pair_row_count=_get_int('min_pair_row_count'),
            allow_single_marker_inference=_get_bool(
                'allow_single_marker_tracking'
            ),
        )

        self.offset_alpha = _get_float('offset_smoothing_alpha')
        self.heading_alpha = _get_float('heading_smoothing_alpha')
        self.preview_alpha = _get_float('preview_smoothing_alpha')
        self.lane_width_alpha = _get_float('lane_width_update_alpha')
        self.lane_center_alpha = _get_float('lane_center_update_alpha')
        self.min_tracking_valid_streak = _get_int('min_tracking_valid_streak')
        self.max_tracking_hold_frames = _get_int('max_tracking_hold_frames')
        self.publish_debug_images = _get_bool('publish_debug_images')

        self.bridge = CvBridge()
        self.offset_publisher = self.create_publisher(
            Float32, lane_offset_topic, 10
        )
        self.heading_publisher = self.create_publisher(
            Float32, lane_heading_topic, 10
        )
        self.preview_publisher = self.create_publisher(
            Float32, lane_preview_topic, 10
        )
        self.tracking_valid_publisher = self.create_publisher(
            Bool, lane_tracking_valid_topic, 10
        )
        self.lane_state_publisher = self.create_publisher(
            String, lane_state_topic, 10
        )
        self.debug_overlay_publisher = None
        self.debug_mask_publisher = None
        self.debug_source_publisher = None
        if self.publish_debug_images:
            self.debug_overlay_publisher = self.create_publisher(
                Image, debug_overlay_topic, 10
            )
            self.debug_mask_publisher = self.create_publisher(
                Image, debug_mask_topic, 10
            )
            self.debug_source_publisher = self.create_publisher(
                Image, debug_source_topic, 10
            )

        self.subscription = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )

        # Runtime state.
        self.smoothed_offset: Optional[float] = None
        self.smoothed_heading: Optional[float] = None
        self.smoothed_preview: Optional[float] = None
        self.reference_lane_center_x: Optional[float] = None
        self.estimated_lane_width_px: Optional[float] = None
        self.valid_streak = 0
        self.invalid_streak = 0
        self.last_result: Optional[LaneDetectionResult] = None
        self.last_lane_state = LANE_STATE_LOST

        self.get_logger().info(
            'Lane detector ready. '
            f'image_topic={image_topic}, '
            f'roi_start_ratio={self.detection_config.roi_start_ratio:.2f}, '
            f'lane_color_mode={self.detection_config.lane_color_mode}, '
            f'publish_debug_images={self.publish_debug_images}'
        )

    # ------------------------------------------------------------------
    # Image callback
    # ------------------------------------------------------------------
    def image_callback(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().error(f'Failed to convert image: {exc}')
            return
        if frame is None or frame.size == 0:
            return

        height, width = frame.shape[:2]
        roi_start = int(
            round(height * float(self.detection_config.roi_start_ratio))
        )
        roi_start = max(0, min(roi_start, height - 2))
        roi = frame[roi_start:, :]
        mask = build_lane_mask(roi, self.detection_config)

        result = detect_lane(
            frame=frame,
            config=self.detection_config,
            precomputed_mask=mask,
            reference_lane_center_x=self.reference_lane_center_x,
            estimated_lane_width_px=self.estimated_lane_width_px,
        )

        detected = result.offset is not None
        stability = update_tracking_stability(
            detected=detected,
            previous_valid_streak=self.valid_streak,
            previous_invalid_streak=self.invalid_streak,
            has_previous_output=self.smoothed_offset is not None,
            min_tracking_valid_streak=self.min_tracking_valid_streak,
            max_tracking_hold_frames=self.max_tracking_hold_frames,
        )
        self.valid_streak = stability.next_valid_streak
        self.invalid_streak = stability.next_invalid_streak
        self.tracking_valid_publisher.publish(
            Bool(data=stability.tracking_valid)
        )

        if stability.hold_previous_output:
            self._publish_measurements(
                offset_value=self.smoothed_offset,
                heading_value=self.smoothed_heading,
                preview_value=self.smoothed_preview,
            )
            self.lane_state_publisher.publish(String(data=self.last_lane_state))
            if self.publish_debug_images:
                self._publish_debug(
                    msg=msg,
                    frame=frame,
                    mask=mask,
                    roi_start=roi_start,
                    display_result=self.last_result,
                    display_offset=self.smoothed_offset,
                    display_preview=self.smoothed_preview,
                    display_lane_state=self.last_lane_state,
                    tracking_valid=True,
                )
            return

        if not stability.tracking_valid or not detected:
            self.smoothed_offset = None
            self.smoothed_heading = None
            self.smoothed_preview = None
            self.last_lane_state = result.lane_state
            self.lane_state_publisher.publish(
                String(data=self.last_lane_state)
            )
            if self.publish_debug_images:
                self._publish_debug(
                    msg=msg,
                    frame=frame,
                    mask=mask,
                    roi_start=roi_start,
                    display_result=result if detected else None,
                    display_offset=None,
                    display_preview=None,
                    display_lane_state=self.last_lane_state,
                    tracking_valid=False,
                )
            return

        # Valid detection: smooth and publish.
        self.smoothed_offset = smooth_value(
            self.smoothed_offset, result.offset, self.offset_alpha
        )
        self.smoothed_heading = smooth_value(
            self.smoothed_heading, result.heading_error, self.heading_alpha
        )
        self.smoothed_preview = smooth_value(
            self.smoothed_preview, result.preview_offset, self.preview_alpha
        )
        if result.lane_state == LANE_STATE_DOUBLE:
            self.estimated_lane_width_px = smooth_value(
                self.estimated_lane_width_px,
                result.measured_lane_width_px,
                self.lane_width_alpha,
            )
        self.reference_lane_center_x = smooth_value(
            self.reference_lane_center_x,
            result.lane_center_x,
            self.lane_center_alpha,
        )
        self.last_lane_state = result.lane_state
        self.last_result = result

        self._publish_measurements(
            offset_value=self.smoothed_offset,
            heading_value=self.smoothed_heading,
            preview_value=self.smoothed_preview,
        )
        self.lane_state_publisher.publish(String(data=self.last_lane_state))

        if self.publish_debug_images:
            self._publish_debug(
                msg=msg,
                frame=frame,
                mask=mask,
                roi_start=roi_start,
                display_result=result,
                display_offset=self.smoothed_offset,
                display_preview=self.smoothed_preview,
                display_lane_state=self.last_lane_state,
                tracking_valid=True,
            )

    # ------------------------------------------------------------------
    # Publish helpers
    # ------------------------------------------------------------------
    def _publish_measurements(
        self,
        offset_value: Optional[float],
        heading_value: Optional[float],
        preview_value: Optional[float],
    ) -> None:
        if offset_value is None:
            return
        self.offset_publisher.publish(Float32(data=float(offset_value)))
        self.heading_publisher.publish(
            Float32(data=float(heading_value) if heading_value is not None else 0.0)
        )
        self.preview_publisher.publish(
            Float32(
                data=float(preview_value)
                if preview_value is not None
                else float(offset_value)
            )
        )

    def _publish_debug(
        self,
        msg: Image,
        frame: np.ndarray,
        mask: np.ndarray,
        roi_start: int,
        display_result: Optional[LaneDetectionResult],
        display_offset: Optional[float],
        display_preview: Optional[float],
        display_lane_state: str,
        tracking_valid: bool,
    ) -> None:
        if self.debug_overlay_publisher is None:
            return

        source_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        source_msg.header = msg.header
        self.debug_source_publisher.publish(source_msg)

        mask_bgr = np.zeros_like(frame)
        if mask.size > 0:
            roi_mask = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            mask_bgr[roi_start : roi_start + roi_mask.shape[0], :] = roi_mask
        mask_msg = self.bridge.cv2_to_imgmsg(mask_bgr, encoding='bgr8')
        mask_msg.header = msg.header
        self.debug_mask_publisher.publish(mask_msg)

        overlay = frame.copy()
        height, width = overlay.shape[:2]
        cv2.rectangle(
            overlay,
            (0, 0),
            (width - 1, roi_start - 1),
            (30, 30, 30),
            thickness=-1,
        )
        cv2.addWeighted(overlay, 0.65, frame, 0.35, 0, dst=overlay)
        image_center_x = int(round(width / 2.0))
        cv2.line(
            overlay,
            (image_center_x, roi_start),
            (image_center_x, height - 1),
            (80, 80, 80),
            1,
        )

        if display_result is not None:
            if display_result.left_marker_x is not None:
                cv2.line(
                    overlay,
                    (int(display_result.left_marker_x), height - 1),
                    (int(display_result.left_marker_x), roi_start),
                    (0, 255, 255),
                    2,
                )
            if display_result.right_marker_x is not None:
                cv2.line(
                    overlay,
                    (int(display_result.right_marker_x), height - 1),
                    (int(display_result.right_marker_x), roi_start),
                    (0, 255, 255),
                    2,
                )
            if display_result.lane_center_x is not None:
                cx = int(round(display_result.lane_center_x))
                cv2.line(
                    overlay,
                    (cx, height - 1),
                    (cx, roi_start),
                    (0, 255, 0) if tracking_valid else (0, 165, 255),
                    2,
                )

        status_color = (0, 255, 0) if tracking_valid else (0, 0, 255)
        offset_text = (
            f'offset={display_offset:+.3f}' if display_offset is not None
            else 'offset=--'
        )
        preview_text = (
            f'preview={display_preview:+.3f}' if display_preview is not None
            else 'preview=--'
        )
        cv2.putText(
            overlay,
            f'{display_lane_state} {offset_text} {preview_text}',
            (8, max(roi_start - 8, 16)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            status_color,
            1,
            cv2.LINE_AA,
        )

        overlay_msg = self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
        overlay_msg.header = msg.header
        self.debug_overlay_publisher.publish(overlay_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LaneDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
