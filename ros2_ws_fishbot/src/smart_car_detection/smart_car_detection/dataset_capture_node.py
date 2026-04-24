from __future__ import annotations

import csv
from pathlib import Path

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

from smart_car_detection.dataset_capture_logic import (
    build_capture_filename,
    build_relative_capture_path,
    normalize_capture_interval,
    should_capture_frame,
)
from smart_car_detection.detection_logic import (
    DEFAULT_ENVIRONMENT_LABEL,
    normalize_environment_label,
)


class DatasetCaptureNode(Node):
    def __init__(self) -> None:
        super().__init__('dataset_capture_node')
        default_output_dir = str(Path.home() / 'smart_car_datasets' / 'raw_capture')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter(
            'environment_topic',
            '/perception/environment_label',
        )
        self.declare_parameter(
            'output_dir',
            default_output_dir,
        )
        self.declare_parameter('capture_interval_sec', 1.0)
        self.declare_parameter('filename_prefix', 'frame')
        self.declare_parameter('image_format', 'png')
        self.declare_parameter('manifest_filename', 'captures.csv')
        self.declare_parameter('use_environment_subdirs', True)
        self.declare_parameter(
            'default_environment_label',
            DEFAULT_ENVIRONMENT_LABEL,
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
        output_dir = (
            self.get_parameter('output_dir')
            .get_parameter_value()
            .string_value
        )
        self.capture_interval_sec = normalize_capture_interval(
            self.get_parameter('capture_interval_sec')
            .get_parameter_value()
            .double_value
        )
        self.filename_prefix = (
            self.get_parameter('filename_prefix')
            .get_parameter_value()
            .string_value
        )
        self.image_format = (
            self.get_parameter('image_format')
            .get_parameter_value()
            .string_value
        )
        self.manifest_filename = (
            self.get_parameter('manifest_filename')
            .get_parameter_value()
            .string_value
        )
        self.use_environment_subdirs = (
            self.get_parameter('use_environment_subdirs')
            .get_parameter_value()
            .bool_value
        )
        self.default_environment_label = normalize_environment_label(
            self.get_parameter('default_environment_label')
            .get_parameter_value()
            .string_value
        )

        self.bridge = CvBridge()
        self.output_dir = Path(output_dir).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.manifest_path = self.output_dir / self.manifest_filename
        self.current_environment_label = self.default_environment_label
        self.last_capture_time_sec: float | None = None

        self.ensure_manifest_file()

        self.create_subscription(
            Image,
            image_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            String,
            environment_topic,
            self.environment_callback,
            10,
        )

        self.get_logger().info(
            'Dataset capture ready. '
            f'image_topic={image_topic}, '
            f'environment_topic={environment_topic}, '
            f'output_dir={self.output_dir}, '
            f'capture_interval_sec={self.capture_interval_sec:.2f}, '
            f'image_format={self.image_format}, '
            f'use_environment_subdirs={self.use_environment_subdirs}'
        )

    def ensure_manifest_file(self) -> None:
        if self.manifest_path.exists():
            return

        with self.manifest_path.open(
            'w',
            encoding='utf-8',
            newline='',
        ) as file:
            writer = csv.writer(file)
            writer.writerow(
                [
                    'timestamp_ns',
                    'environment_label',
                    'relative_image_path',
                ]
            )

    def environment_callback(self, msg: String) -> None:
        self.current_environment_label = normalize_environment_label(msg.data)

    def image_callback(self, msg: Image) -> None:
        timestamp_ns = self.resolve_timestamp_ns(msg)
        current_time_sec = timestamp_ns / 1e9
        if not should_capture_frame(
            last_capture_time_sec=self.last_capture_time_sec,
            current_time_sec=current_time_sec,
            capture_interval_sec=self.capture_interval_sec,
        ):
            return

        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8',
            )
        except CvBridgeError as exc:
            self.get_logger().error(f'Failed to convert image: {exc}')
            return

        filename = build_capture_filename(
            filename_prefix=self.filename_prefix,
            timestamp_ns=timestamp_ns,
            image_format=self.image_format,
        )
        relative_path = build_relative_capture_path(
            label=self.current_environment_label,
            filename=filename,
            use_environment_subdirs=self.use_environment_subdirs,
        )
        absolute_path = self.output_dir / relative_path
        absolute_path.parent.mkdir(parents=True, exist_ok=True)

        if not cv2.imwrite(str(absolute_path), frame):
            self.get_logger().error(
                f'Failed to save image to {absolute_path}'
            )
            return

        self.append_manifest_row(
            timestamp_ns=timestamp_ns,
            environment_label=self.current_environment_label,
            relative_image_path=relative_path.as_posix(),
        )
        self.last_capture_time_sec = current_time_sec
        self.get_logger().info(
            'Captured dataset frame. '
            f'label={self.current_environment_label}, '
            f'path={relative_path.as_posix()}'
        )

    def resolve_timestamp_ns(self, msg: Image) -> int:
        if msg.header.stamp.sec != 0 or msg.header.stamp.nanosec != 0:
            return (
                msg.header.stamp.sec * 1_000_000_000
                + msg.header.stamp.nanosec
            )
        return self.get_clock().now().nanoseconds

    def append_manifest_row(
        self,
        timestamp_ns: int,
        environment_label: str,
        relative_image_path: str,
    ) -> None:
        with self.manifest_path.open(
            'a',
            encoding='utf-8',
            newline='',
        ) as file:
            writer = csv.writer(file)
            writer.writerow(
                [
                    timestamp_ns,
                    environment_label,
                    relative_image_path,
                ]
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DatasetCaptureNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
