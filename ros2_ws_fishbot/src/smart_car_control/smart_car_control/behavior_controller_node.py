import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

from smart_car_control.control_policy import (
    BehaviorControllerConfig,
    DEFAULT_ENVIRONMENT_LABEL,
    LOST_LANE_STATE,
    SLOW_OBJECT_LABEL,
    STOP_OBJECT_LABEL,
    EnvironmentOverrideState,
    apply_environment_override,
    build_control_command,
    expire_environment_override_state,
    limit_step,
    normalize_environment_label,
    normalize_lane_state,
    select_lane_search_direction,
    update_environment_override_state,
    update_centering_bias,
)


class BehaviorControllerNode(Node):
    def __init__(self) -> None:
        super().__init__('behavior_controller_node')
        self.declare_parameter(
            'lane_offset_topic',
            '/perception/lane_offset',
        )
        self.declare_parameter(
            'lane_heading_topic',
            '/perception/lane_heading_error',
        )
        self.declare_parameter(
            'lane_preview_topic',
            '/perception/lane_preview_offset',
        )
        self.declare_parameter(
            'lane_tracking_valid_topic',
            '/perception/lane_tracking_valid',
        )
        self.declare_parameter(
            'lane_state_topic',
            '/perception/lane_state',
        )
        self.declare_parameter(
            'environment_topic',
            '/perception/environment_label',
        )
        self.declare_parameter(
            'default_environment_label',
            DEFAULT_ENVIRONMENT_LABEL,
        )
        self.declare_parameter(
            'stop_environment_label',
            STOP_OBJECT_LABEL,
        )
        self.declare_parameter(
            'slow_environment_label',
            SLOW_OBJECT_LABEL,
        )
        self.declare_parameter('stop_override_duration', 10.0)
        self.declare_parameter('slow_override_duration', 3.0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('base_speed', 0.2)
        self.declare_parameter('slow_speed', 0.1)
        self.declare_parameter('single_lane_speed', 0.12)
        self.declare_parameter('steering_gain', 0.8)
        self.declare_parameter('heading_gain', 0.55)
        self.declare_parameter('preview_gain', 0.45)
        self.declare_parameter('derivative_gain', 0.18)
        self.declare_parameter('max_angular_speed', 1.5)
        self.declare_parameter('steering_slowdown_gain', 0.82)
        self.declare_parameter('min_speed_scale', 0.35)
        self.declare_parameter('lane_timeout', 0.5)
        self.declare_parameter('lane_reacquire_speed', 0.02)
        self.declare_parameter('lane_reacquire_timeout', 0.8)
        self.declare_parameter(
            'lane_reacquire_max_abs_tracking_error',
            0.10,
        )
        self.declare_parameter('lane_search_enabled', True)
        self.declare_parameter('lane_search_timeout', 0.0)
        self.declare_parameter('lane_search_angular_speed', 0.22)
        self.declare_parameter('lane_search_phase_duration', 0.8)
        self.declare_parameter('camera_offset', 0.0)
        self.declare_parameter('offset_deadband', 0.015)
        self.declare_parameter('heading_deadband', 0.025)
        self.declare_parameter('preview_deadband', 0.02)
        self.declare_parameter('centering_bias_gain', 0.04)
        self.declare_parameter('centering_bias_limit', 0.04)
        self.declare_parameter('centering_bias_decay', 0.92)
        self.declare_parameter('straight_heading_threshold', 0.18)
        self.declare_parameter('angular_step_limit', 0.12)
        self.declare_parameter('centered_preview_offset_threshold', 0.05)
        self.declare_parameter('centered_preview_excess_threshold', 0.10)
        self.declare_parameter('centered_preview_gain_scale', 0.45)
        self.declare_parameter('opposing_heading_scale', 0.2)
        self.declare_parameter('opposing_preview_scale', 0.1)
        self.declare_parameter('opposing_offset_threshold', 0.05)
        self.declare_parameter('curve_outward_bias_gain', 0.04)
        self.declare_parameter('curve_outward_bias_limit', 0.045)
        self.declare_parameter('curve_outward_bias_threshold', 0.08)
        self.declare_parameter('curve_speed_slowdown_gain', 0.22)
        self.declare_parameter('single_lane_max_abs_offset', 0.35)
        self.declare_parameter('single_lane_steering_gain_scale', 0.60)
        self.declare_parameter('single_lane_heading_gain_scale', 0.0)
        self.declare_parameter('single_lane_preview_gain_scale', 0.0)
        self.declare_parameter('center_settle_offset_threshold', 0.035)
        self.declare_parameter('center_settle_heading_threshold', 0.060)
        self.declare_parameter('center_settle_preview_threshold', 0.080)
        self.declare_parameter('angular_smoothing_alpha', 0.16)

        lane_offset_topic = self.get_parameter(
            'lane_offset_topic'
        ).get_parameter_value().string_value
        lane_heading_topic = self.get_parameter(
            'lane_heading_topic'
        ).get_parameter_value().string_value
        lane_preview_topic = self.get_parameter(
            'lane_preview_topic'
        ).get_parameter_value().string_value
        lane_tracking_valid_topic = self.get_parameter(
            'lane_tracking_valid_topic'
        ).get_parameter_value().string_value
        lane_state_topic = self.get_parameter(
            'lane_state_topic'
        ).get_parameter_value().string_value
        environment_topic = self.get_parameter(
            'environment_topic'
        ).get_parameter_value().string_value
        self.default_environment_label = normalize_environment_label(
            self.get_parameter('default_environment_label')
            .get_parameter_value()
            .string_value
        )
        self.stop_environment_label = normalize_environment_label(
            self.get_parameter('stop_environment_label')
            .get_parameter_value()
            .string_value
        )
        self.slow_environment_label = normalize_environment_label(
            self.get_parameter('slow_environment_label')
            .get_parameter_value()
            .string_value
        )
        cmd_vel_topic = self.get_parameter(
            'cmd_vel_topic'
        ).get_parameter_value().string_value

        self.control_config = BehaviorControllerConfig(
            base_speed=self.get_parameter('base_speed')
            .get_parameter_value()
            .double_value,
            slow_speed=self.get_parameter('slow_speed')
            .get_parameter_value()
            .double_value,
            single_lane_speed=self.get_parameter('single_lane_speed')
            .get_parameter_value()
            .double_value,
            steering_gain=self.get_parameter('steering_gain')
            .get_parameter_value()
            .double_value,
            heading_gain=self.get_parameter('heading_gain')
            .get_parameter_value()
            .double_value,
            preview_gain=self.get_parameter('preview_gain')
            .get_parameter_value()
            .double_value,
            derivative_gain=self.get_parameter('derivative_gain')
            .get_parameter_value()
            .double_value,
            max_angular_speed=self.get_parameter('max_angular_speed')
            .get_parameter_value()
            .double_value,
            steering_slowdown_gain=self.get_parameter(
                'steering_slowdown_gain'
            )
            .get_parameter_value()
            .double_value,
            min_speed_scale=self.get_parameter('min_speed_scale')
            .get_parameter_value()
            .double_value,
            lane_timeout_sec=self.get_parameter('lane_timeout')
            .get_parameter_value()
            .double_value,
            lane_reacquire_speed=self.get_parameter(
                'lane_reacquire_speed'
            )
            .get_parameter_value()
            .double_value,
            lane_reacquire_timeout_sec=self.get_parameter(
                'lane_reacquire_timeout'
            )
            .get_parameter_value()
            .double_value,
            lane_reacquire_max_abs_tracking_error=self.get_parameter(
                'lane_reacquire_max_abs_tracking_error'
            )
            .get_parameter_value()
            .double_value,
            lane_search_enabled=self.get_parameter('lane_search_enabled')
            .get_parameter_value()
            .bool_value,
            lane_search_timeout_sec=self.get_parameter('lane_search_timeout')
            .get_parameter_value()
            .double_value,
            lane_search_angular_speed=self.get_parameter(
                'lane_search_angular_speed'
            )
            .get_parameter_value()
            .double_value,
            lane_search_phase_duration_sec=self.get_parameter(
                'lane_search_phase_duration'
            )
            .get_parameter_value()
            .double_value,
            camera_offset=self.get_parameter('camera_offset')
            .get_parameter_value()
            .double_value,
            offset_deadband=self.get_parameter('offset_deadband')
            .get_parameter_value()
            .double_value,
            heading_deadband=self.get_parameter('heading_deadband')
            .get_parameter_value()
            .double_value,
            preview_deadband=self.get_parameter('preview_deadband')
            .get_parameter_value()
            .double_value,
            centering_bias_gain=self.get_parameter('centering_bias_gain')
            .get_parameter_value()
            .double_value,
            centering_bias_limit=self.get_parameter('centering_bias_limit')
            .get_parameter_value()
            .double_value,
            centering_bias_decay=self.get_parameter('centering_bias_decay')
            .get_parameter_value()
            .double_value,
            straight_heading_threshold=self.get_parameter(
                'straight_heading_threshold'
            )
            .get_parameter_value()
            .double_value,
            angular_step_limit=self.get_parameter('angular_step_limit')
            .get_parameter_value()
            .double_value,
            centered_preview_offset_threshold=self.get_parameter(
                'centered_preview_offset_threshold'
            )
            .get_parameter_value()
            .double_value,
            centered_preview_excess_threshold=self.get_parameter(
                'centered_preview_excess_threshold'
            )
            .get_parameter_value()
            .double_value,
            centered_preview_gain_scale=self.get_parameter(
                'centered_preview_gain_scale'
            )
            .get_parameter_value()
            .double_value,
            opposing_heading_scale=self.get_parameter(
                'opposing_heading_scale'
            )
            .get_parameter_value()
            .double_value,
            opposing_preview_scale=self.get_parameter(
                'opposing_preview_scale'
            )
            .get_parameter_value()
            .double_value,
            opposing_offset_threshold=self.get_parameter(
                'opposing_offset_threshold'
            )
            .get_parameter_value()
            .double_value,
            curve_outward_bias_gain=self.get_parameter(
                'curve_outward_bias_gain'
            )
            .get_parameter_value()
            .double_value,
            curve_outward_bias_limit=self.get_parameter(
                'curve_outward_bias_limit'
            )
            .get_parameter_value()
            .double_value,
            curve_outward_bias_threshold=self.get_parameter(
                'curve_outward_bias_threshold'
            )
            .get_parameter_value()
            .double_value,
            curve_speed_slowdown_gain=self.get_parameter(
                'curve_speed_slowdown_gain'
            )
            .get_parameter_value()
            .double_value,
            single_lane_max_abs_offset=self.get_parameter(
                'single_lane_max_abs_offset'
            )
            .get_parameter_value()
            .double_value,
            single_lane_steering_gain_scale=self.get_parameter(
                'single_lane_steering_gain_scale'
            )
            .get_parameter_value()
            .double_value,
            single_lane_heading_gain_scale=self.get_parameter(
                'single_lane_heading_gain_scale'
            )
            .get_parameter_value()
            .double_value,
            single_lane_preview_gain_scale=self.get_parameter(
                'single_lane_preview_gain_scale'
            )
            .get_parameter_value()
            .double_value,
            center_settle_offset_threshold=self.get_parameter(
                'center_settle_offset_threshold'
            )
            .get_parameter_value()
            .double_value,
            center_settle_heading_threshold=self.get_parameter(
                'center_settle_heading_threshold'
            )
            .get_parameter_value()
            .double_value,
            center_settle_preview_threshold=self.get_parameter(
                'center_settle_preview_threshold'
            )
            .get_parameter_value()
            .double_value,
        )
        self.angular_smoothing_alpha = self.get_parameter(
            'angular_smoothing_alpha'
        ).get_parameter_value().double_value
        self.stop_override_duration_sec = self.get_parameter(
            'stop_override_duration'
        ).get_parameter_value().double_value
        self.slow_override_duration_sec = self.get_parameter(
            'slow_override_duration'
        ).get_parameter_value().double_value

        self.latest_lane_offset = None
        self.latest_lane_heading_error = 0.0
        self.latest_lane_preview_offset = None
        self.latest_lane_tracking_valid = False
        self.latest_lane_state = LOST_LANE_STATE
        self.latest_lane_signal_time = None
        self.latest_lane_time = None
        self.latest_environment = DEFAULT_ENVIRONMENT_LABEL
        self.environment_override_state = EnvironmentOverrideState()
        self.smoothed_angular_speed = None
        self.centering_bias = 0.0
        self.previous_tracking_error = None
        self.lane_search_active = False
        self.lane_search_direction = 1.0
        self.lane_search_phase_started_sec = None

        self.publisher = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.create_subscription(
            Float32,
            lane_offset_topic,
            self.lane_callback,
            10,
        )
        self.create_subscription(
            Float32,
            lane_heading_topic,
            self.heading_callback,
            10,
        )
        self.create_subscription(
            Float32,
            lane_preview_topic,
            self.preview_callback,
            10,
        )
        self.create_subscription(
            Bool,
            lane_tracking_valid_topic,
            self.lane_tracking_valid_callback,
            10,
        )
        self.create_subscription(
            String,
            lane_state_topic,
            self.lane_state_callback,
            10,
        )
        self.create_subscription(
            String,
            environment_topic,
            self.environment_callback,
            10,
        )
        self.timer = self.create_timer(0.1, self.publish_command)

        self.get_logger().info(
            'Behavior controller ready. '
            f'lane_offset_topic={lane_offset_topic}, '
            f'lane_heading_topic={lane_heading_topic}, '
            f'lane_preview_topic={lane_preview_topic}, '
            f'lane_tracking_valid_topic={lane_tracking_valid_topic}, '
            f'lane_state_topic={lane_state_topic}, '
            f'environment_topic={environment_topic}, '
            f'default_environment_label={self.default_environment_label}, '
            f'stop_environment_label={self.stop_environment_label}, '
            f'slow_environment_label={self.slow_environment_label}, '
            f'cmd_vel_topic={cmd_vel_topic}, '
            f'lane_search_enabled={self.control_config.lane_search_enabled}, '
            f'lane_search_angular_speed='
            f'{self.control_config.lane_search_angular_speed:.2f}'
        )

    def lane_callback(self, msg: Float32) -> None:
        self.latest_lane_offset = msg.data
        self.latest_lane_time = self.get_clock().now()
        self.latest_lane_signal_time = self.latest_lane_time

    def heading_callback(self, msg: Float32) -> None:
        self.latest_lane_heading_error = msg.data

    def preview_callback(self, msg: Float32) -> None:
        self.latest_lane_preview_offset = msg.data

    def lane_tracking_valid_callback(self, msg: Bool) -> None:
        self.latest_lane_tracking_valid = msg.data
        self.latest_lane_signal_time = self.get_clock().now()

    def lane_state_callback(self, msg: String) -> None:
        self.latest_lane_state = normalize_lane_state(msg.data)

    def environment_callback(self, msg: String) -> None:
        self.latest_environment = self.map_environment_label(msg.data)
        self.environment_override_state = self.update_environment_override(
            environment_label=self.latest_environment,
        )

    def publish_command(self) -> None:
        self.environment_override_state = self.expire_environment_override()
        now_sec = self.get_clock().now().nanoseconds / 1e9
        lane_age_sec = None
        if self.latest_lane_signal_time is not None:
            lane_age = self.get_clock().now() - self.latest_lane_signal_time
            lane_age_sec = lane_age.nanoseconds / 1e9

        lane_tracking_available = (
            self.latest_lane_tracking_valid
            and self.latest_lane_offset is not None
            and lane_age_sec is not None
            and lane_age_sec <= self.control_config.lane_timeout_sec
        )
        lane_offset = self.latest_lane_offset
        lane_heading_error = self.latest_lane_heading_error
        lane_preview_offset = self.latest_lane_preview_offset
        lane_state = self.latest_lane_state
        if not lane_tracking_available:
            lane_offset = None
            lane_heading_error = None
            lane_preview_offset = None
            lane_state = LOST_LANE_STATE
        self.centering_bias = update_centering_bias(
            previous_bias=self.centering_bias,
            lane_offset=lane_offset,
            lane_heading_error=lane_heading_error,
            lane_available=lane_tracking_available,
            config=self.control_config,
        )

        command = build_control_command(
            lane_offset=lane_offset,
            lane_heading_error=lane_heading_error,
            lane_preview_offset=lane_preview_offset,
            lane_bias_correction=self.centering_bias,
            environment_label=self.latest_environment,
            lane_age_sec=lane_age_sec,
            config=self.control_config,
            lane_state=lane_state,
            previous_tracking_error=self.previous_tracking_error,
            lane_confirmed=lane_tracking_available,
        )
        active_override_label = self.environment_override_state.active_label
        command = apply_environment_override(
            command,
            active_override_label,
            self.control_config,
        )

        cmd = Twist()
        cmd.linear.x = command.linear_speed
        if active_override_label == STOP_OBJECT_LABEL:
            self.reset_lane_search_state()
            self.smoothed_angular_speed = 0.0
            self.previous_tracking_error = None
            cmd.angular.z = 0.0
        elif command.lane_available:
            self.reset_lane_search_state()
            self.previous_tracking_error = command.tracking_error
            filtered_angular_speed = smooth_value(
                self.smoothed_angular_speed,
                command.angular_speed,
                self.angular_smoothing_alpha,
            )
            self.smoothed_angular_speed = limit_step(
                self.smoothed_angular_speed,
                filtered_angular_speed,
                self.control_config.angular_step_limit,
            )
            cmd.angular.z = self.smoothed_angular_speed
        elif command.search_active:
            self.previous_tracking_error = None
            target_search_angular_speed = self.compute_lane_search_angular_speed(
                now_sec=now_sec
            )
            self.smoothed_angular_speed = limit_step(
                self.smoothed_angular_speed,
                target_search_angular_speed,
                self.control_config.angular_step_limit,
            )
            cmd.angular.z = self.smoothed_angular_speed
        else:
            self.reset_lane_search_state()
            self.smoothed_angular_speed = 0.0
            self.previous_tracking_error = None
            cmd.angular.z = 0.0
        self.publisher.publish(cmd)

    def compute_lane_search_angular_speed(self, now_sec: float) -> float:
        desired_direction = select_lane_search_direction(
            lane_offset=self.latest_lane_offset,
            lane_preview_offset=self.latest_lane_preview_offset,
            lane_heading_error=self.latest_lane_heading_error,
            fallback_direction=self.lane_search_direction,
        )
        if not self.lane_search_active:
            self.lane_search_active = True
            self.lane_search_direction = desired_direction
            self.lane_search_phase_started_sec = now_sec
        elif (
            self.lane_search_phase_started_sec is not None
            and self.control_config.lane_search_phase_duration_sec > 0.0
            and now_sec - self.lane_search_phase_started_sec
            >= self.control_config.lane_search_phase_duration_sec
        ):
            self.lane_search_direction *= -1.0
            self.lane_search_phase_started_sec = now_sec
        return (
            self.control_config.lane_search_angular_speed
            * self.lane_search_direction
        )

    def reset_lane_search_state(self) -> None:
        self.lane_search_active = False
        self.lane_search_phase_started_sec = None

    def update_environment_override(
        self,
        environment_label: str,
    ) -> EnvironmentOverrideState:
        previous_state = self.environment_override_state
        updated_state = update_environment_override_state(
            previous_state=previous_state,
            environment_label=environment_label,
            now_sec=self.get_clock().now().nanoseconds / 1e9,
            stop_duration_sec=self.stop_override_duration_sec,
            slow_duration_sec=self.slow_override_duration_sec,
        )
        self.log_environment_override_transition(
            previous_state,
            updated_state,
        )
        return updated_state

    def expire_environment_override(self) -> EnvironmentOverrideState:
        previous_state = self.environment_override_state
        updated_state = expire_environment_override_state(
            previous_state,
            self.get_clock().now().nanoseconds / 1e9,
        )
        self.log_environment_override_transition(
            previous_state,
            updated_state,
        )
        return updated_state

    def log_environment_override_transition(
        self,
        previous_state: EnvironmentOverrideState,
        updated_state: EnvironmentOverrideState,
    ) -> None:
        if previous_state.active_label == updated_state.active_label:
            return

        if updated_state.active_label is None:
            self.get_logger().info('Environment override cleared.')
            return

        if updated_state.expires_at_sec is None:
            remaining_sec = 0.0
        else:
            remaining_sec = max(
                updated_state.expires_at_sec
                - self.get_clock().now().nanoseconds / 1e9,
                0.0,
            )
        self.get_logger().info(
            'Environment override active: '
            f'label={updated_state.active_label}, '
            f'duration={remaining_sec:.1f}s'
        )

    def map_environment_label(self, label: str) -> str:
        normalized_label = normalize_environment_label(label)

        if normalized_label == self.default_environment_label:
            return DEFAULT_ENVIRONMENT_LABEL
        if normalized_label == self.stop_environment_label:
            return STOP_OBJECT_LABEL
        if normalized_label == self.slow_environment_label:
            return SLOW_OBJECT_LABEL
        return normalized_label


def smooth_value(
    previous_value: float | None,
    current_value: float,
    alpha: float,
) -> float:
    if previous_value is None:
        return current_value

    clamped_alpha = min(max(alpha, 0.0), 1.0)
    return (
        clamped_alpha * current_value
        + (1.0 - clamped_alpha) * previous_value
    )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BehaviorControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
