from geometry_msgs.msg import Twist
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from smart_car_hardware.chassis_kinematics import (
    DifferentialDriveCommandData,
    build_differential_drive_command,
    build_stale_command,
)
from smart_car_interfaces.msg import DifferentialDriveCommand


class ChassisAdapterNode(Node):
    def __init__(self) -> None:
        super().__init__('chassis_adapter_node')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter(
            'drive_command_topic',
            '/chassis/drive_command',
        )
        self.declare_parameter(
            'wheel_speeds_topic',
            '/chassis/wheel_speed_setpoints',
        )
        self.declare_parameter('publish_legacy_wheel_array', True)
        self.declare_parameter('track_width', 0.34)
        self.declare_parameter('wheel_radius', 0.07)
        self.declare_parameter('max_linear_speed', 0.6)
        self.declare_parameter('max_angular_speed', 2.5)
        self.declare_parameter('max_wheel_angular_speed', 12.0)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('publish_rate', 20.0)

        cmd_vel_topic = (
            self.get_parameter('cmd_vel_topic')
            .get_parameter_value()
            .string_value
        )
        drive_command_topic = (
            self.get_parameter('drive_command_topic')
            .get_parameter_value()
            .string_value
        )
        wheel_speeds_topic = (
            self.get_parameter('wheel_speeds_topic')
            .get_parameter_value()
            .string_value
        )
        self.publish_legacy_wheel_array = (
            self.get_parameter('publish_legacy_wheel_array')
            .get_parameter_value()
            .bool_value
        )
        self.track_width = (
            self.get_parameter('track_width')
            .get_parameter_value()
            .double_value
        )
        self.wheel_radius = (
            self.get_parameter('wheel_radius')
            .get_parameter_value()
            .double_value
        )
        self.max_linear_speed = (
            self.get_parameter('max_linear_speed')
            .get_parameter_value()
            .double_value
        )
        self.max_angular_speed = (
            self.get_parameter('max_angular_speed')
            .get_parameter_value()
            .double_value
        )
        self.max_wheel_angular_speed = (
            self.get_parameter('max_wheel_angular_speed')
            .get_parameter_value()
            .double_value
        )
        self.cmd_timeout = (
            self.get_parameter('cmd_timeout')
            .get_parameter_value()
            .double_value
        )
        publish_rate = (
            self.get_parameter('publish_rate')
            .get_parameter_value()
            .double_value
        )

        self.latest_linear_speed = 0.0
        self.latest_angular_speed = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.drive_command_publisher = self.create_publisher(
            DifferentialDriveCommand,
            drive_command_topic,
            10,
        )
        self.legacy_wheel_speeds_publisher = None
        if self.publish_legacy_wheel_array:
            self.legacy_wheel_speeds_publisher = self.create_publisher(
                Float32MultiArray,
                wheel_speeds_topic,
                10,
            )
        self.subscription = self.create_subscription(
            Twist,
            cmd_vel_topic,
            self.cmd_callback,
            10,
        )
        self.timer = self.create_timer(
            1.0 / publish_rate,
            self.publish_wheel_speeds,
        )

        self.get_logger().info(
            'Chassis adapter ready. '
            f'cmd_vel_topic={cmd_vel_topic}, '
            f'drive_command_topic={drive_command_topic}, '
            f'wheel_speeds_topic={wheel_speeds_topic}, '
            f'publish_legacy_wheel_array={self.publish_legacy_wheel_array}'
        )

    def cmd_callback(self, msg: Twist) -> None:
        self.latest_linear_speed = self.clamp(
            msg.linear.x,
            self.max_linear_speed,
        )
        self.latest_angular_speed = self.clamp(
            msg.angular.z,
            self.max_angular_speed,
        )
        self.last_cmd_time = self.get_clock().now()

    def publish_wheel_speeds(self) -> None:
        command = self.compute_drive_command()
        drive_command_msg = DifferentialDriveCommand()
        drive_command_msg.stamp = self.get_clock().now().to_msg()
        drive_command_msg.linear_velocity_mps = command.linear_velocity_mps
        drive_command_msg.angular_velocity_radps = (
            command.angular_velocity_radps
        )
        drive_command_msg.left_wheel_angular_velocity_radps = (
            command.left_wheel_angular_velocity_radps
        )
        drive_command_msg.right_wheel_angular_velocity_radps = (
            command.right_wheel_angular_velocity_radps
        )
        drive_command_msg.command_stale = command.command_stale
        self.drive_command_publisher.publish(drive_command_msg)

        if self.legacy_wheel_speeds_publisher is not None:
            wheel_speeds = [
                command.left_wheel_angular_velocity_radps,
                command.right_wheel_angular_velocity_radps,
                command.left_wheel_angular_velocity_radps,
                command.right_wheel_angular_velocity_radps,
            ]
            self.legacy_wheel_speeds_publisher.publish(
                Float32MultiArray(data=wheel_speeds)
            )

    def compute_drive_command(self) -> DifferentialDriveCommandData:
        if self.command_is_stale():
            return build_stale_command()
        return build_differential_drive_command(
            linear_velocity_mps=self.latest_linear_speed,
            angular_velocity_radps=self.latest_angular_speed,
            track_width_m=self.track_width,
            wheel_radius_m=self.wheel_radius,
            max_linear_speed_mps=self.max_linear_speed,
            max_angular_speed_radps=self.max_angular_speed,
            max_wheel_angular_speed_radps=self.max_wheel_angular_speed,
        )

    def command_is_stale(self) -> bool:
        elapsed = self.get_clock().now() - self.last_cmd_time
        return elapsed > Duration(seconds=self.cmd_timeout)

    @staticmethod
    def clamp(value: float, limit: float) -> float:
        if value > limit:
            return limit
        if value < -limit:
            return -limit
        return value


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ChassisAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop_msg = DifferentialDriveCommand()
        stop_msg.stamp = node.get_clock().now().to_msg()
        stop_msg.command_stale = True
        node.drive_command_publisher.publish(stop_msg)
        if node.legacy_wheel_speeds_publisher is not None:
            node.legacy_wheel_speeds_publisher.publish(
                Float32MultiArray(data=[0.0, 0.0, 0.0, 0.0])
            )
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
