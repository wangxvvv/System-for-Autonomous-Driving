from __future__ import annotations

import os
import warnings
from typing import Any

import cv2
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
from std_msgs.msg import String

from smart_car_detection.detection_logic import (
    DEFAULT_ENVIRONMENT_LABEL,
    DetectionCandidate,
    MOCK_DETECTOR_MODE,
    STOP_OBJECT_LABEL,
    SLOW_OBJECT_LABEL,
    TemporalLabelState,
    YOLO_DETECTOR_MODE,
    format_detection_status,
    map_output_label,
    normalize_detector_mode,
    normalize_environment_label,
    resolve_detection_label,
    should_run_inference,
    update_temporal_label_state,
)


class EnvironmentDetectorNode(Node):
    def __init__(self) -> None:
        super().__init__('environment_detector_node')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter(
            'environment_topic',
            '/perception/environment_label',
        )
        self.declare_parameter(
            'mock_input_topic',
            '/perception/environment_mock_label',
        )
        self.declare_parameter('detector_mode', MOCK_DETECTOR_MODE)
        self.declare_parameter('model_path', '')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('min_confirmed_frames', 2)
        self.declare_parameter('max_inference_fps', 0.0)
        self.declare_parameter('stop_class_name', STOP_OBJECT_LABEL)
        self.declare_parameter('slow_class_name', SLOW_OBJECT_LABEL)
        self.declare_parameter('default_label', DEFAULT_ENVIRONMENT_LABEL)
        self.declare_parameter('stop_label', STOP_OBJECT_LABEL)
        self.declare_parameter('slow_label', SLOW_OBJECT_LABEL)
        self.declare_parameter('publish_debug_status', True)
        self.declare_parameter(
            'debug_status_topic',
            '/perception/environment_debug/status',
        )
        self.declare_parameter('publish_debug_overlay', False)
        self.declare_parameter(
            'debug_overlay_topic',
            '/perception/environment_debug/overlay',
        )

        image_topic = (
            self.get_parameter('image_topic')
            .get_parameter_value()
            .string_value
        )
        environment_topic = (
            self.get_parameter('environment_topic')
            .get_parameter_value()
            .string_value
        )
        mock_input_topic = (
            self.get_parameter('mock_input_topic')
            .get_parameter_value()
            .string_value
        )
        self.detector_mode = normalize_detector_mode(
            self.get_parameter('detector_mode')
            .get_parameter_value()
            .string_value
        )
        self.model_path = (
            self.get_parameter('model_path')
            .get_parameter_value()
            .string_value
        )
        self.confidence_threshold = (
            self.get_parameter('confidence_threshold')
            .get_parameter_value()
            .double_value
        )
        self.min_confirmed_frames = (
            self.get_parameter('min_confirmed_frames')
            .get_parameter_value()
            .integer_value
        )
        self.max_inference_fps = (
            self.get_parameter('max_inference_fps')
            .get_parameter_value()
            .double_value
        )
        self.stop_class_name = (
            self.get_parameter('stop_class_name')
            .get_parameter_value()
            .string_value
        )
        self.slow_class_name = (
            self.get_parameter('slow_class_name')
            .get_parameter_value()
            .string_value
        )
        self.default_label = normalize_environment_label(
            self.get_parameter('default_label')
            .get_parameter_value()
            .string_value
        )
        self.stop_label = normalize_environment_label(
            self.get_parameter('stop_label')
            .get_parameter_value()
            .string_value
        )
        self.slow_label = normalize_environment_label(
            self.get_parameter('slow_label')
            .get_parameter_value()
            .string_value
        )
        self.publish_debug_status = (
            self.get_parameter('publish_debug_status')
            .get_parameter_value()
            .bool_value
        )
        debug_status_topic = (
            self.get_parameter('debug_status_topic')
            .get_parameter_value()
            .string_value
        )
        self.publish_debug_overlay = (
            self.get_parameter('publish_debug_overlay')
            .get_parameter_value()
            .bool_value
        )
        debug_overlay_topic = (
            self.get_parameter('debug_overlay_topic')
            .get_parameter_value()
            .string_value
        )
        self.supported_mock_labels = {
            self.default_label,
            self.stop_label,
            self.slow_label,
        }

        self.bridge = CvBridge()
        self.temporal_label_state = TemporalLabelState()
        self.last_observed_label = DEFAULT_ENVIRONMENT_LABEL
        self.last_detection_candidates: list[DetectionCandidate] = []
        self.last_inference_time_sec: float | None = None
        self.last_published_label = self.default_label
        self.publisher = self.create_publisher(String, environment_topic, 10)
        self.debug_status_publisher = None
        self.debug_overlay_publisher = None
        if self.publish_debug_status:
            self.debug_status_publisher = self.create_publisher(
                String,
                debug_status_topic,
                10,
            )
        if self.publish_debug_overlay:
            self.debug_overlay_publisher = self.create_publisher(
                Image,
                debug_overlay_topic,
                10,
            )
        self.subscription = self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )
        self.mock_subscription = self.create_subscription(
            String,
            mock_input_topic,
            self.mock_input_callback,
            10,
        )
        self.yolo_backend = 'disabled'
        self.yolo_model = self.load_yolo_model()
        self.class_names = self.extract_class_names()

        self.get_logger().info(
            f'Environment detector ready. image_topic={image_topic}, '
            f'environment_topic={environment_topic}, '
            f'mock_input_topic={mock_input_topic}, '
            f'detector_mode={self.detector_mode}, '
            f'yolo_backend={self.yolo_backend}, '
            f'model_path={self.model_path}, '
            f'confidence_threshold={self.confidence_threshold:.2f}, '
            f'min_confirmed_frames={self.min_confirmed_frames}, '
            f'max_inference_fps={self.max_inference_fps:.2f}, '
            f'stop_class_name={self.stop_class_name}, '
            f'slow_class_name={self.slow_class_name}, '
            f'default_label={self.default_label}, '
            f'stop_label={self.stop_label}, '
            f'slow_label={self.slow_label}, '
            f'publish_debug_status={self.publish_debug_status}, '
            f'publish_debug_overlay={self.publish_debug_overlay}'
        )

    def image_callback(self, msg: Image) -> None:
        frame = None
        if (
            self.detector_mode == YOLO_DETECTOR_MODE
            or self.publish_debug_overlay
        ):
            frame = self.convert_image_message(msg)

        if self.detector_mode == MOCK_DETECTOR_MODE:
            published_label = self.publish_environment_label(
                DEFAULT_ENVIRONMENT_LABEL
            )
            self.publish_debug_outputs(
                msg=msg,
                frame=frame,
                candidates=[],
                observed_label=DEFAULT_ENVIRONMENT_LABEL,
                published_label=published_label,
                temporal_state=TemporalLabelState(),
                inference_state='mock',
                inference_age_ms=None,
            )
            return

        if frame is None:
            published_label = self.publish_environment_label(
                DEFAULT_ENVIRONMENT_LABEL
            )
            self.publish_debug_outputs(
                msg=msg,
                frame=None,
                candidates=[],
                observed_label=DEFAULT_ENVIRONMENT_LABEL,
                published_label=published_label,
                temporal_state=TemporalLabelState(),
                inference_state='unavailable',
                inference_age_ms=None,
            )
            return

        now_sec = self.get_clock().now().nanoseconds / 1e9
        inference_state = 'live'
        if should_run_inference(
            last_inference_time_sec=self.last_inference_time_sec,
            now_sec=now_sec,
            max_inference_fps=self.max_inference_fps,
        ):
            candidates, observed_label = self.detect_environment(frame)
            self.last_detection_candidates = candidates
            self.last_observed_label = observed_label
            self.last_inference_time_sec = now_sec
            self.temporal_label_state = update_temporal_label_state(
                previous_state=self.temporal_label_state,
                observed_label=observed_label,
                min_confirmed_frames=self.min_confirmed_frames,
            )
        else:
            inference_state = 'throttled'
            candidates = self.last_detection_candidates
            observed_label = self.last_observed_label

        inference_age_ms = None
        if self.last_inference_time_sec is not None:
            inference_age_ms = (
                now_sec - self.last_inference_time_sec
            ) * 1000.0

        published_label = self.publish_environment_label(
            self.temporal_label_state.published_label
        )
        self.publish_debug_outputs(
            msg=msg,
            frame=frame,
            candidates=candidates,
            observed_label=observed_label,
            published_label=published_label,
            temporal_state=self.temporal_label_state,
            inference_state=inference_state,
            inference_age_ms=inference_age_ms,
        )

    def mock_input_callback(self, msg: String) -> None:
        if self.detector_mode != MOCK_DETECTOR_MODE:
            self.get_logger().warning(
                'Ignoring mock label because detector_mode is not mock.'
            )
            return

        label = normalize_environment_label(msg.data)
        if label not in self.supported_mock_labels:
            self.get_logger().warning(
                'Ignoring unsupported mock label: '
                f'{label}. Supported labels: '
                f'{sorted(self.supported_mock_labels)}'
            )
            return

        published_label = self.publish_environment_label(label)
        self.publish_debug_status_message(
            observed_label=label,
            published_label=published_label,
            temporal_state=TemporalLabelState(
                candidate_label=label,
                candidate_count=1,
                published_label=published_label,
            ),
            candidates=[],
        )
        self.get_logger().info(f'Published mock environment label: {label}')

    def publish_environment_label(self, label: str) -> str:
        normalized_label = self.map_output_label(label)

        self.publisher.publish(String(data=normalized_label))
        if normalized_label != self.last_published_label:
            self.get_logger().info(
                f'Environment label changed: {normalized_label}'
            )
            self.last_published_label = normalized_label
        return normalized_label

    def publish_debug_outputs(
        self,
        msg: Image,
        frame,
        candidates: list[DetectionCandidate],
        observed_label: str,
        published_label: str,
        temporal_state: TemporalLabelState,
        inference_state: str,
        inference_age_ms: float | None,
    ) -> None:
        self.publish_debug_status_message(
            observed_label=observed_label,
            published_label=published_label,
            temporal_state=temporal_state,
            candidates=candidates,
            inference_state=inference_state,
            inference_age_ms=inference_age_ms,
        )
        if frame is not None:
            self.publish_debug_overlay_frame(
                msg=msg,
                frame=frame,
                candidates=candidates,
                observed_label=observed_label,
                published_label=published_label,
                temporal_state=temporal_state,
                inference_state=inference_state,
                inference_age_ms=inference_age_ms,
            )

    def publish_debug_status_message(
        self,
        observed_label: str,
        published_label: str,
        temporal_state: TemporalLabelState,
        candidates: list[DetectionCandidate],
        inference_state: str,
        inference_age_ms: float | None,
    ) -> None:
        if self.debug_status_publisher is None:
            return

        status_text = format_detection_status(
            detector_mode=self.detector_mode,
            observed_label=self.map_output_label(observed_label),
            published_label=self.map_output_label(published_label),
            temporal_state=TemporalLabelState(
                candidate_label=self.map_output_label(
                    temporal_state.candidate_label
                ),
                candidate_count=temporal_state.candidate_count,
                published_label=self.map_output_label(
                    temporal_state.published_label
                ),
            ),
            min_confirmed_frames=self.min_confirmed_frames,
            candidates=candidates,
            inference_state=inference_state,
            inference_age_ms=inference_age_ms,
        )
        self.debug_status_publisher.publish(String(data=status_text))

    def publish_debug_overlay_frame(
        self,
        msg: Image,
        frame,
        candidates: list[DetectionCandidate],
        observed_label: str,
        published_label: str,
        temporal_state: TemporalLabelState,
        inference_state: str,
        inference_age_ms: float | None,
    ) -> None:
        if self.debug_overlay_publisher is None:
            return

        overlay = self.build_debug_overlay(
            frame=frame,
            candidates=candidates,
            observed_label=observed_label,
            published_label=published_label,
            temporal_state=temporal_state,
            inference_state=inference_state,
            inference_age_ms=inference_age_ms,
        )
        overlay_msg = self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
        overlay_msg.header = msg.header
        self.debug_overlay_publisher.publish(overlay_msg)

    def convert_image_message(self, msg: Image):
        try:
            return self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8',
            )
        except CvBridgeError as exc:
            self.get_logger().error(f'Failed to convert image: {exc}')
            return None

    def load_yolo_model(self) -> Any:
        if self.detector_mode != YOLO_DETECTOR_MODE:
            self.yolo_backend = 'disabled'
            return None

        if not self.model_path:
            self.yolo_backend = 'missing_model_path'
            self.get_logger().warning(
                'detector_mode=yolo but model_path is empty. '
                'The detector will publish the default label until a '
                'model is configured.'
            )
            return None

        if not os.path.isfile(self.model_path):
            self.yolo_backend = 'missing_model_file'
            self.get_logger().warning(
                f'YOLO model file not found: {self.model_path}. '
                'The detector will publish the default label.'
            )
            return None

        try:
            from ultralytics import YOLO
        except ImportError:
            self.yolo_backend = 'missing_ultralytics'
            self.get_logger().warning(
                'ultralytics is not installed. '
                'The detector will publish the default label until the '
                'dependency is installed.'
            )
            return None

        try:
            model = YOLO(self.model_path)
            self.yolo_backend = 'ultralytics'
            return model
        except Exception as exc:  # pragma: no cover - runtime dependent
            if self.is_legacy_yolov5_model_error(exc):
                self.get_logger().warning(
                    'Ultralytics rejected the configured model as a '
                    'legacy YOLOv5 checkpoint. Falling back to '
                    'torch.hub yolov5 loader.'
                )
                return self.load_legacy_yolov5_model()

            self.yolo_backend = 'ultralytics_load_failed'
            self.get_logger().error(
                f'Failed to load YOLO model from {self.model_path}: {exc}'
            )
            return None

    def is_legacy_yolov5_model_error(self, exc: Exception) -> bool:
        message = str(exc)
        return (
            'YOLOv5 model' in message
            or 'NOT forwards compatible' in message
        )

    def load_legacy_yolov5_model(self) -> Any:
        try:
            import torch
        except ImportError:
            self.yolo_backend = 'missing_torch'
            self.get_logger().error(
                'Failed to import torch for YOLOv5 fallback loading.'
            )
            return None

        warnings.filterwarnings(
            'ignore',
            message=r'`torch\.cuda\.amp\.autocast\(args\.\.\.\)` is deprecated\..*',
            category=FutureWarning,
        )
        os.environ.setdefault('YOLOv5_AUTOINSTALL', 'False')
        cache_repo_dir = os.path.join(
            os.path.expanduser('~'),
            '.cache',
            'torch',
            'hub',
            'ultralytics_yolov5_master',
        )

        try:
            if os.path.isdir(cache_repo_dir):
                model = torch.hub.load(
                    cache_repo_dir,
                    'custom',
                    path=self.model_path,
                    source='local',
                    verbose=False,
                )
                self.yolo_backend = 'yolov5_local'
                return model

            model = torch.hub.load(
                'ultralytics/yolov5',
                'custom',
                path=self.model_path,
                trust_repo=True,
                skip_validation=True,
                verbose=False,
            )
            self.yolo_backend = 'yolov5_hub'
            return model
        except Exception as exc:  # pragma: no cover - runtime dependent
            self.yolo_backend = 'yolov5_hub_load_failed'
            self.get_logger().error(
                'Failed to load legacy YOLOv5 model via torch.hub: '
                f'{exc}'
            )
            return None

    def extract_class_names(self) -> dict[int, str]:
        if self.yolo_model is None:
            return {}

        names = getattr(self.yolo_model, 'names', {})
        if isinstance(names, dict):
            return {
                int(index): str(name)
                for index, name in names.items()
            }
        if isinstance(names, list):
            return {
                index: str(name)
                for index, name in enumerate(names)
            }
        return {}

    def detect_environment(
        self,
        frame,
    ) -> tuple[list[DetectionCandidate], str]:
        if self.yolo_model is None:
            return [], DEFAULT_ENVIRONMENT_LABEL

        try:
            results = self.run_yolo_inference(frame)
        except Exception as exc:  # pragma: no cover - runtime dependent
            self.get_logger().error(f'YOLO inference failed: {exc}')
            return [], DEFAULT_ENVIRONMENT_LABEL

        candidates = self.extract_detection_candidates(results)
        observed_label = resolve_detection_label(
            candidates=candidates,
            stop_class_name=self.stop_class_name,
            slow_class_name=self.slow_class_name,
            confidence_threshold=self.confidence_threshold,
        )
        return candidates, observed_label

    def run_yolo_inference(self, frame: Any) -> Any:
        if self.yolo_model is None:
            return None

        if self.yolo_backend in ('yolov5_hub', 'yolov5_local'):
            return self.yolo_model(frame)

        predict = getattr(self.yolo_model, 'predict', None)
        if callable(predict):
            return list(predict(frame, verbose=False))
        return list(self.yolo_model(frame, verbose=False))

    def extract_detection_candidates(
        self,
        results: Any,
    ) -> list[DetectionCandidate]:
        if not results:
            return []

        if hasattr(results, 'pred'):
            predictions = getattr(results, 'pred', None)
            if not predictions:
                return []

            prediction = predictions[0]
            if prediction is None:
                return []

            if hasattr(prediction, 'tolist'):
                prediction_rows = prediction.tolist()
            else:
                prediction_rows = list(prediction)

            candidates: list[DetectionCandidate] = []
            for row in prediction_rows:
                if len(row) < 6:
                    continue

                bbox_xyxy = (
                    float(row[0]),
                    float(row[1]),
                    float(row[2]),
                    float(row[3]),
                )
                class_index = int(row[5])
                confidence = float(row[4])
                class_name = self.class_names.get(
                    class_index,
                    str(class_index),
                )
                candidates.append(
                    DetectionCandidate(
                        class_name=class_name,
                        confidence=confidence,
                        bbox_xyxy=bbox_xyxy,
                    )
                )
            return candidates

        result = results[0]
        boxes = getattr(result, 'boxes', None)
        if boxes is None:
            return []

        candidates: list[DetectionCandidate] = []
        for box in boxes:
            class_index = int(self.extract_scalar(getattr(box, 'cls', 0)))
            confidence = float(self.extract_scalar(getattr(box, 'conf', 0.0)))
            class_name = self.class_names.get(class_index, str(class_index))
            bbox_xyxy = self.extract_bbox_xyxy(getattr(box, 'xyxy', None))
            candidates.append(
                DetectionCandidate(
                    class_name=class_name,
                    confidence=confidence,
                    bbox_xyxy=bbox_xyxy,
                )
            )
        return candidates

    def build_debug_overlay(
        self,
        frame,
        candidates: list[DetectionCandidate],
        observed_label: str,
        published_label: str,
        temporal_state: TemporalLabelState,
        inference_state: str,
        inference_age_ms: float | None,
    ):
        overlay = frame.copy()
        height, width = overlay.shape[:2]

        panel_height = min(138, height)
        panel = overlay[:panel_height, :].copy()
        overlay[:panel_height, :] = cv2.addWeighted(
            panel,
            0.35,
            panel * 0,
            0.65,
            0.0,
        )

        for candidate in candidates:
            if candidate.bbox_xyxy is None:
                continue
            x1, y1, x2, y2 = candidate.bbox_xyxy
            x1 = max(0, min(width - 1, int(round(float(x1)))))
            y1 = max(0, min(height - 1, int(round(float(y1)))))
            x2 = max(0, min(width - 1, int(round(float(x2)))))
            y2 = max(0, min(height - 1, int(round(float(y2)))))
            if x2 <= x1 or y2 <= y1:
                continue
            color = self.select_candidate_color(candidate.class_name)
            cv2.rectangle(
                overlay,
                (x1, y1),
                (x2, y2),
                color,
                2,
            )
            cv2.putText(
                overlay,
                f'{candidate.class_name} {candidate.confidence:.2f}',
                (x1, max(y1 - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                color,
                2,
                cv2.LINE_AA,
            )

        lines = self.build_debug_lines(
            observed_label=observed_label,
            published_label=published_label,
            temporal_state=temporal_state,
            candidates=candidates,
            inference_state=inference_state,
            inference_age_ms=inference_age_ms,
        )
        for line_index, line_text in enumerate(lines):
            cv2.putText(
                overlay,
                line_text,
                (18, 30 + line_index * 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.62,
                (245, 245, 245),
                2,
                cv2.LINE_AA,
            )
        return overlay

    def build_debug_lines(
        self,
        observed_label: str,
        published_label: str,
        temporal_state: TemporalLabelState,
        candidates: list[DetectionCandidate],
        inference_state: str,
        inference_age_ms: float | None,
    ) -> list[str]:
        mapped_observed_label = self.map_output_label(observed_label)
        mapped_published_label = self.map_output_label(published_label)
        mapped_candidate_label = self.map_output_label(
            temporal_state.candidate_label
        )
        candidate_summaries = [
            f'{candidate.class_name}:{candidate.confidence:.2f}'
            for candidate in candidates[:3]
        ]
        raw_candidates = (
            ', '.join(candidate_summaries)
            if candidate_summaries
            else 'none'
        )
        required_frames = max(self.min_confirmed_frames, 1)
        age_text = 'na'
        if inference_age_ms is not None:
            age_text = f'{max(inference_age_ms, 0.0):.0f}ms'
        return [
            f'mode={self.detector_mode} inference={inference_state}',
            f'observed={mapped_observed_label}',
            f'published={mapped_published_label}',
            (
                f'confirm={mapped_candidate_label} '
                f'{temporal_state.candidate_count}/{required_frames}'
            ),
            f'age={age_text}',
            f'raw={raw_candidates}',
        ]

    def select_candidate_color(
        self,
        class_name: str,
    ) -> tuple[int, int, int]:
        normalized_class_name = class_name.strip().lower()
        if normalized_class_name == self.stop_class_name.strip().lower():
            return (60, 60, 255)
        if normalized_class_name == self.slow_class_name.strip().lower():
            return (0, 210, 255)
        return (190, 190, 190)

    def extract_bbox_xyxy(
        self,
        value: Any,
    ) -> tuple[int, int, int, int] | None:
        if value is None:
            return None

        current_value = value
        if hasattr(current_value, 'tolist'):
            current_value = current_value.tolist()
        while (
            isinstance(current_value, list)
            and len(current_value) == 1
            and isinstance(current_value[0], list)
        ):
            current_value = current_value[0]
        if not isinstance(current_value, list) or len(current_value) < 4:
            return None

        x1 = int(round(float(current_value[0])))
        y1 = int(round(float(current_value[1])))
        x2 = int(round(float(current_value[2])))
        y2 = int(round(float(current_value[3])))
        return x1, y1, x2, y2

    def extract_scalar(self, value: Any) -> Any:
        current_value = value
        if hasattr(current_value, 'tolist'):
            current_value = current_value.tolist()
        while isinstance(current_value, list):
            if not current_value:
                return 0.0
            current_value = current_value[0]
        if hasattr(current_value, 'item'):
            return current_value.item()
        return current_value

    def map_output_label(self, label: str) -> str:
        return map_output_label(
            label,
            default_label=self.default_label,
            stop_label=self.stop_label,
            slow_label=self.slow_label,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EnvironmentDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
