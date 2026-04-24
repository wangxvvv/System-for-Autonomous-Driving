from __future__ import annotations

from contextlib import suppress

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class USBCameraNode(Node):
    def __init__(self) -> None:
        super().__init__('usb_camera_node')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('device_index', 0)
        self.declare_parameter('frame_width', 640)
        self.declare_parameter('frame_height', 480)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('frame_id', 'camera_frame')

        image_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        device_index = self.get_parameter('device_index').get_parameter_value().integer_value
        frame_width = self.get_parameter('frame_width').get_parameter_value().integer_value
        frame_height = self.get_parameter('frame_height').get_parameter_value().integer_value
        fps = self.get_parameter('fps').get_parameter_value().double_value
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value

        timer_period = 1.0 / max(fps, 1.0)
        self.bridge = CvBridge()
        self.publisher = self.create_publisher(
            Image,
            image_topic,
            qos_profile_sensor_data,
        )
        self.capture = cv2.VideoCapture(int(device_index))
        if not self.capture.isOpened():
            raise RuntimeError(
                f'Failed to open USB camera device {device_index}. '
                'Check /dev/video* mapping and permissions.'
            )
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, int(frame_width))
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, int(frame_height))
        self.capture.set(cv2.CAP_PROP_FPS, float(fps))
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info(
            'USB camera ready. '
            f'image_topic={image_topic}, '
            f'device_index={device_index}, '
            f'frame_width={frame_width}, '
            f'frame_height={frame_height}, '
            f'fps={fps:.2f}, '
            f'frame_id={self.frame_id}'
        )

    def timer_callback(self) -> None:
        ok, frame = self.capture.read()
        if not ok or frame is None:
            self.get_logger().warning('USB camera frame read failed.', throttle_duration_sec=2.0)
            return

        image_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        image_msg.header.stamp = self.get_clock().now().to_msg()
        image_msg.header.frame_id = self.frame_id
        self.publisher.publish(image_msg)

    def destroy_node(self) -> bool:
        with suppress(Exception):
            if hasattr(self, 'capture') and self.capture is not None:
                self.capture.release()
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = USBCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
