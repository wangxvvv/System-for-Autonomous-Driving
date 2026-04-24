from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    cmd_vel_topic_arg = DeclareLaunchArgument(
        'cmd_vel_topic',
        default_value='/cmd_vel',
        description='Velocity command topic consumed by the chassis adapter.',
    )
    drive_command_topic_arg = DeclareLaunchArgument(
        'drive_command_topic',
        default_value='/chassis/drive_command',
        description=(
            'Typed differential-drive command topic for the real chassis.'
        ),
    )
    wheel_speeds_topic_arg = DeclareLaunchArgument(
        'wheel_speeds_topic',
        default_value='/chassis/wheel_speed_setpoints',
        description='Legacy wheel speed setpoint array topic.',
    )
    publish_legacy_wheel_array_arg = DeclareLaunchArgument(
        'publish_legacy_wheel_array',
        default_value='true',
        description=(
            'Whether to keep publishing the legacy wheel speed array.'
        ),
    )
    track_width_arg = DeclareLaunchArgument(
        'track_width',
        default_value='0.34',
        description='Left-right wheel spacing of the target chassis.',
    )
    wheel_radius_arg = DeclareLaunchArgument(
        'wheel_radius',
        default_value='0.07',
        description='Wheel radius of the target chassis.',
    )

    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    drive_command_topic = LaunchConfiguration('drive_command_topic')
    wheel_speeds_topic = LaunchConfiguration('wheel_speeds_topic')
    publish_legacy_wheel_array = LaunchConfiguration(
        'publish_legacy_wheel_array'
    )
    track_width = LaunchConfiguration('track_width')
    wheel_radius = LaunchConfiguration('wheel_radius')

    chassis_adapter_node = Node(
        package='smart_car_hardware',
        executable='chassis_adapter_node',
        name='chassis_adapter_node',
        output='screen',
        parameters=[
            {'cmd_vel_topic': cmd_vel_topic},
            {'drive_command_topic': drive_command_topic},
            {'wheel_speeds_topic': wheel_speeds_topic},
            {
                'publish_legacy_wheel_array': ParameterValue(
                    publish_legacy_wheel_array,
                    value_type=bool,
                )
            },
            {'track_width': ParameterValue(track_width, value_type=float)},
            {'wheel_radius': ParameterValue(wheel_radius, value_type=float)},
        ],
    )

    return LaunchDescription(
        [
            cmd_vel_topic_arg,
            drive_command_topic_arg,
            wheel_speeds_topic_arg,
            publish_legacy_wheel_array_arg,
            track_width_arg,
            wheel_radius_arg,
            chassis_adapter_node,
        ]
    )
