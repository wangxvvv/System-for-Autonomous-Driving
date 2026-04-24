import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    bringup_share = get_package_share_directory('smart_car_bringup')
    default_rviz_config = os.path.join(
        bringup_share,
        'rviz',
        'sensor_visualization.rviz',
    )

    start_rviz_arg = DeclareLaunchArgument(
        'start_rviz',
        default_value='true',
        description=(
            'Start RViz2 for real sensor, odometry and TF visualization.'
        ),
    )
    start_image_view_arg = DeclareLaunchArgument(
        'start_image_view',
        default_value='true',
        description='Start rqt_image_view for the real camera stream.',
    )
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_config,
        description='RViz config used for sensor visualization.',
    )

    start_rviz = LaunchConfiguration('start_rviz')
    start_image_view = LaunchConfiguration('start_image_view')
    rviz_config = LaunchConfiguration('rviz_config')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_sensor_visualization',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(start_rviz),
    )

    image_view_process = ExecuteProcess(
        cmd=['rqt', '--standalone', 'rqt_image_view'],
        output='screen',
        condition=IfCondition(start_image_view),
    )

    return LaunchDescription(
        [
            start_rviz_arg,
            start_image_view_arg,
            rviz_config_arg,
            rviz_node,
            image_view_process,
        ]
    )
