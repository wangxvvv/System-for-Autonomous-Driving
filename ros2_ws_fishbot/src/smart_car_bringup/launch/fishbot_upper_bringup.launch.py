from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use /clock if another machine provides it.',
    )
    enable_micro_ros_agent_arg = DeclareLaunchArgument(
        'enable_micro_ros_agent',
        default_value=EnvironmentVariable(
            'SMART_CAR_ENABLE_MICRO_ROS_AGENT',
            default_value='true',
        ),
        description='Start the micro-ROS agent that bridges /cmd_vel and sensor topics to the FishBot chassis.',
    )
    micro_ros_transport_arg = DeclareLaunchArgument(
        'micro_ros_transport',
        default_value=EnvironmentVariable(
            'SMART_CAR_MICROROS_TRANSPORT',
            default_value='udp4',
        ),
        description='micro-ROS agent transport (udp4/serial/...).',
    )
    micro_ros_port_arg = DeclareLaunchArgument(
        'micro_ros_port',
        default_value=EnvironmentVariable(
            'SMART_CAR_MICROROS_PORT',
            default_value='8888',
        ),
        description='UDP port the micro-ROS agent listens on.',
    )
    enable_lane_arg = DeclareLaunchArgument(
        'enable_lane',
        default_value='true',
        description='Start the lane detector on the PC upper computer.',
    )
    enable_detection_arg = DeclareLaunchArgument(
        'enable_detection',
        default_value='true',
        description='Start the environment detector on the PC upper computer.',
    )
    enable_control_arg = DeclareLaunchArgument(
        'enable_control',
        default_value='true',
        description='Start the behavior controller on the PC upper computer.',
    )
    enable_dataset_capture_arg = DeclareLaunchArgument(
        'enable_dataset_capture',
        default_value='false',
        description='Optionally save labeled camera frames on the PC upper computer.',
    )
    enable_camera_arg = DeclareLaunchArgument(
        'enable_camera',
        default_value=EnvironmentVariable(
            'SMART_CAR_ENABLE_CAMERA',
            default_value='false',
        ),
        description='Whether the PC upper computer should start the configured camera driver.',
    )
    camera_driver_arg = DeclareLaunchArgument(
        'camera_driver',
        default_value=EnvironmentVariable(
            'SMART_CAR_CAMERA_DRIVER',
            default_value='fishbot',
        ),
        description='Camera driver mode: fishbot or usb.',
    )
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value=EnvironmentVariable(
            'SMART_CAR_IMAGE_TOPIC',
            default_value='/camera/image_raw',
        ),
        description='Image topic consumed by the perception nodes.',
    )
    fishbot_framesize_arg = DeclareLaunchArgument(
        'fishbot_framesize',
        default_value=EnvironmentVariable(
            'SMART_CAR_FISHBOT_FRAMESIZE',
            default_value='7',
        ),
        description='FishBot camera frame size enum. 8=VGA, 7=HVGA, 5=QVGA.',
    )
    fishbot_quality_arg = DeclareLaunchArgument(
        'fishbot_quality',
        default_value=EnvironmentVariable(
            'SMART_CAR_FISHBOT_QUALITY',
            default_value='6',
        ),
        description='FishBot camera JPEG quality. Lower is sharper/heavier.',
    )
    fishbot_led_intensity_arg = DeclareLaunchArgument(
        'fishbot_led_intensity',
        default_value=EnvironmentVariable(
            'SMART_CAR_FISHBOT_LED_INTENSITY',
            default_value='96',
        ),
        description='FishBot camera LED intensity, 0-255.',
    )
    fishbot_hmirror_arg = DeclareLaunchArgument(
        'fishbot_hmirror',
        default_value=EnvironmentVariable(
            'SMART_CAR_FISHBOT_HMIRROR',
            default_value='0',
        ),
        description='FishBot camera horizontal mirror, 0 or 1.',
    )
    fishbot_vflip_arg = DeclareLaunchArgument(
        'fishbot_vflip',
        default_value=EnvironmentVariable(
            'SMART_CAR_FISHBOT_VFLIP',
            default_value='1',
        ),
        description='FishBot camera vertical flip, 0 or 1.',
    )
    lane_roi_start_ratio_arg = DeclareLaunchArgument(
        'lane_roi_start_ratio',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_ROI_START_RATIO',
            default_value='0.64',
        ),
        description='Lower bound ratio of the active lane-detection ROI.',
    )
    lane_color_mode_arg = DeclareLaunchArgument(
        'lane_color_mode',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_COLOR_MODE',
            default_value='white',
        ),
        description='Lane color profile: white, yellow, or white_yellow.',
    )
    lane_white_percentile_arg = DeclareLaunchArgument(
        'lane_white_percentile',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_WHITE_PERCENTILE',
            default_value='92.0',
        ),
        description=(
            'Percentile of ROI grayscale used as the adaptive white threshold.'
        ),
    )
    lane_lightness_threshold_arg = DeclareLaunchArgument(
        'lane_lightness_threshold',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_LIGHTNESS_THRESHOLD',
            default_value='90',
        ),
        description='Soft floor for HLS lightness on the white-lane mask.',
    )
    lane_grayscale_threshold_arg = DeclareLaunchArgument(
        'lane_grayscale_threshold',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_GRAYSCALE_THRESHOLD',
            default_value='90',
        ),
        description='Soft floor for grayscale on the white-lane mask.',
    )
    lane_saturation_threshold_arg = DeclareLaunchArgument(
        'lane_saturation_threshold',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_SATURATION_THRESHOLD',
            default_value='140',
        ),
        description='Maximum HLS saturation used by the white-lane mask.',
    )
    lane_white_adaptive_block_size_arg = DeclareLaunchArgument(
        'lane_white_adaptive_block_size',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_WHITE_ADAPTIVE_BLOCK_SIZE',
            default_value='51',
        ),
        description='Odd block size for adaptive white threshold. 0 disables and falls back to the percentile path.',
    )
    lane_white_adaptive_c_arg = DeclareLaunchArgument(
        'lane_white_adaptive_c',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_WHITE_ADAPTIVE_C',
            default_value='-15',
        ),
        description='Offset constant for adaptive white threshold (negative = stricter).',
    )
    lane_white_dark_floor_arg = DeclareLaunchArgument(
        'lane_white_dark_floor',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_WHITE_DARK_FLOOR',
            default_value='60',
        ),
        description='Absolute grayscale floor for the adaptive white mask.',
    )
    lane_min_component_aspect_ratio_arg = DeclareLaunchArgument(
        'lane_min_component_aspect_ratio',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MIN_COMPONENT_ASPECT_RATIO',
            default_value='2.5',
        ),
        description='Drop mask components whose bbox aspect ratio is below this threshold. <=1.0 disables the shape filter.',
    )
    lane_min_component_area_px_arg = DeclareLaunchArgument(
        'lane_min_component_area_px',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MIN_COMPONENT_AREA_PX',
            default_value='30',
        ),
        description='Drop mask components with fewer pixels than this.',
    )
    lane_allow_single_marker_tracking_arg = DeclareLaunchArgument(
        'lane_allow_single_marker_tracking',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_ALLOW_SINGLE_MARKER_TRACKING',
            default_value='false',
        ),
        description='Whether a single detected lane boundary is enough to steer.',
    )
    lane_allow_locked_single_marker_recovery_arg = DeclareLaunchArgument(
        'lane_allow_locked_single_marker_recovery',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_ALLOW_LOCKED_SINGLE_MARKER_RECOVERY',
            default_value='false',
        ),
        description='Whether a locked track may briefly recover from one visible boundary.',
    )
    lane_min_lane_width_ratio_arg = DeclareLaunchArgument(
        'lane_min_lane_width_ratio',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MIN_LANE_WIDTH_RATIO',
            default_value='0.18',
        ),
        description='Minimum lane-width ratio accepted by the lane detector.',
    )
    lane_max_lane_width_ratio_arg = DeclareLaunchArgument(
        'lane_max_lane_width_ratio',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MAX_LANE_WIDTH_RATIO',
            default_value='0.95',
        ),
        description='Maximum lane-width ratio accepted by the lane detector.',
    )
    lane_initial_lane_width_ratio_arg = DeclareLaunchArgument(
        'lane_initial_lane_width_ratio',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_INITIAL_LANE_WIDTH_RATIO',
            default_value='0.22',
        ),
        description='Initial expected lane-width ratio used before stable measurements are available.',
    )
    lane_min_pair_row_count_arg = DeclareLaunchArgument(
        'lane_min_pair_row_count',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MIN_PAIR_ROW_COUNT',
            default_value='2',
        ),
        description='Minimum number of paired support rows required before a two-boundary lane is trusted.',
    )
    lane_min_tracking_valid_streak_arg = DeclareLaunchArgument(
        'lane_min_tracking_valid_streak',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MIN_TRACKING_VALID_STREAK',
            default_value='2',
        ),
        description='How many consecutive stable frames are required before steering.',
    )
    lane_max_tracking_hold_frames_arg = DeclareLaunchArgument(
        'lane_max_tracking_hold_frames',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MAX_TRACKING_HOLD_FRAMES',
            default_value='6',
        ),
        description='How many consecutive dropped frames can reuse the last stable lane result.',
    )
    lane_max_lane_center_jump_ratio_arg = DeclareLaunchArgument(
        'lane_max_lane_center_jump_ratio',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MAX_LANE_CENTER_JUMP_RATIO',
            default_value='0.22',
        ),
        description='Maximum normalized lane-center jump accepted between consecutive valid frames.',
    )
    lane_max_lane_width_error_ratio_arg = DeclareLaunchArgument(
        'lane_max_lane_width_error_ratio',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MAX_LANE_WIDTH_ERROR_RATIO',
            default_value='0.40',
        ),
        description='Maximum normalized lane-width change accepted between consecutive valid frames.',
    )
    lane_max_marker_jump_ratio_arg = DeclareLaunchArgument(
        'lane_max_marker_jump_ratio',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MAX_MARKER_JUMP_RATIO',
            default_value='0.22',
        ),
        description='Maximum normalized boundary-marker jump accepted between consecutive valid frames.',
    )
    lane_yellow_hue_min_arg = DeclareLaunchArgument(
        'lane_yellow_hue_min',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_YELLOW_HUE_MIN',
            default_value='7',
        ),
        description='Lower HLS hue bound used by the yellow-lane mask.',
    )
    lane_yellow_hue_max_arg = DeclareLaunchArgument(
        'lane_yellow_hue_max',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_YELLOW_HUE_MAX',
            default_value='47',
        ),
        description='Upper HLS hue bound used by the yellow-lane mask.',
    )
    lane_yellow_lightness_threshold_arg = DeclareLaunchArgument(
        'lane_yellow_lightness_threshold',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_YELLOW_LIGHTNESS_THRESHOLD',
            default_value='38',
        ),
        description='Minimum HLS lightness used by the yellow-lane mask.',
    )
    lane_yellow_saturation_threshold_arg = DeclareLaunchArgument(
        'lane_yellow_saturation_threshold',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_YELLOW_SATURATION_THRESHOLD',
            default_value='18',
        ),
        description='Minimum HLS saturation used by the yellow-lane mask.',
    )
    lane_publish_debug_images_arg = DeclareLaunchArgument(
        'lane_publish_debug_images',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_PUBLISH_DEBUG_IMAGES',
            default_value='false',
        ),
        description='Publish lane debug overlay and mask topics.',
    )
    cmd_vel_topic_arg = DeclareLaunchArgument(
        'cmd_vel_topic',
        default_value=EnvironmentVariable(
            'SMART_CAR_CMD_VEL_TOPIC',
            default_value='/cmd_vel',
        ),
        description='Velocity topic consumed directly by the FishBot base.',
    )
    control_single_lane_speed_arg = DeclareLaunchArgument(
        'control_single_lane_speed',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_SINGLE_LANE_SPEED',
            default_value='0.08',
        ),
        description='Reduced forward speed used when only one lane boundary is stable.',
    )
    control_stop_override_duration_arg = DeclareLaunchArgument(
        'control_stop_override_duration',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_STOP_OVERRIDE_DURATION',
            default_value='10.0',
        ),
        description='Seconds to keep the robot stopped after a stop event.',
    )
    control_camera_offset_arg = DeclareLaunchArgument(
        'control_camera_offset',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_CAMERA_OFFSET',
            default_value='0.0',
        ),
        description='Static normalized camera-center offset added to lane error.',
    )
    control_derivative_gain_arg = DeclareLaunchArgument(
        'control_derivative_gain',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_DERIVATIVE_GAIN',
            default_value='0.18',
        ),
        description='Derivative gain used to suppress abrupt steering changes.',
    )
    control_lane_search_enabled_arg = DeclareLaunchArgument(
        'control_lane_search_enabled',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_LANE_SEARCH_ENABLED',
            default_value='true',
        ),
        description='Whether the controller should scan left/right while lane tracking is lost.',
    )
    control_lane_search_timeout_arg = DeclareLaunchArgument(
        'control_lane_search_timeout',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_LANE_SEARCH_TIMEOUT',
            default_value='0.0',
        ),
        description='Maximum seconds to keep searching for the lane. 0 means unlimited.',
    )
    control_lane_search_angular_speed_arg = DeclareLaunchArgument(
        'control_lane_search_angular_speed',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_LANE_SEARCH_ANGULAR_SPEED',
            default_value='0.22',
        ),
        description='Small in-place angular speed used while scanning for the lane.',
    )
    control_lane_search_phase_duration_arg = DeclareLaunchArgument(
        'control_lane_search_phase_duration',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_LANE_SEARCH_PHASE_DURATION',
            default_value='0.8',
        ),
        description='Seconds before the lane-search scan reverses direction.',
    )

    micro_ros_agent_node = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        output='screen',
        arguments=[
            LaunchConfiguration('micro_ros_transport'),
            '--port',
            LaunchConfiguration('micro_ros_port'),
        ],
        condition=IfCondition(LaunchConfiguration('enable_micro_ros_agent')),
    )

    include_padbot_upper = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('smart_car_bringup'),
                    'launch',
                    'padbot_upper_bringup.launch.py',
                ]
            )
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'enable_lane': LaunchConfiguration('enable_lane'),
            'enable_detection': LaunchConfiguration('enable_detection'),
            'enable_control': LaunchConfiguration('enable_control'),
            'enable_dataset_capture': LaunchConfiguration(
                'enable_dataset_capture'
            ),
            'enable_camera': LaunchConfiguration('enable_camera'),
            'camera_driver': LaunchConfiguration('camera_driver'),
            'image_topic': LaunchConfiguration('image_topic'),
            'fishbot_framesize': LaunchConfiguration('fishbot_framesize'),
            'fishbot_quality': LaunchConfiguration('fishbot_quality'),
            'fishbot_led_intensity': LaunchConfiguration(
                'fishbot_led_intensity'
            ),
            'fishbot_hmirror': LaunchConfiguration('fishbot_hmirror'),
            'fishbot_vflip': LaunchConfiguration('fishbot_vflip'),
            'lane_roi_start_ratio': LaunchConfiguration(
                'lane_roi_start_ratio'
            ),
            'lane_color_mode': LaunchConfiguration('lane_color_mode'),
            'lane_white_percentile': LaunchConfiguration(
                'lane_white_percentile'
            ),
            'lane_lightness_threshold': LaunchConfiguration(
                'lane_lightness_threshold'
            ),
            'lane_grayscale_threshold': LaunchConfiguration(
                'lane_grayscale_threshold'
            ),
            'lane_saturation_threshold': LaunchConfiguration(
                'lane_saturation_threshold'
            ),
            'lane_white_adaptive_block_size': LaunchConfiguration(
                'lane_white_adaptive_block_size'
            ),
            'lane_white_adaptive_c': LaunchConfiguration(
                'lane_white_adaptive_c'
            ),
            'lane_white_dark_floor': LaunchConfiguration(
                'lane_white_dark_floor'
            ),
            'lane_min_component_aspect_ratio': LaunchConfiguration(
                'lane_min_component_aspect_ratio'
            ),
            'lane_min_component_area_px': LaunchConfiguration(
                'lane_min_component_area_px'
            ),
            'lane_allow_single_marker_tracking': LaunchConfiguration(
                'lane_allow_single_marker_tracking'
            ),
            'lane_allow_locked_single_marker_recovery': LaunchConfiguration(
                'lane_allow_locked_single_marker_recovery'
            ),
            'lane_min_lane_width_ratio': LaunchConfiguration(
                'lane_min_lane_width_ratio'
            ),
            'lane_max_lane_width_ratio': LaunchConfiguration(
                'lane_max_lane_width_ratio'
            ),
            'lane_initial_lane_width_ratio': LaunchConfiguration(
                'lane_initial_lane_width_ratio'
            ),
            'lane_min_pair_row_count': LaunchConfiguration(
                'lane_min_pair_row_count'
            ),
            'lane_min_tracking_valid_streak': LaunchConfiguration(
                'lane_min_tracking_valid_streak'
            ),
            'lane_max_tracking_hold_frames': LaunchConfiguration(
                'lane_max_tracking_hold_frames'
            ),
            'lane_max_lane_center_jump_ratio': LaunchConfiguration(
                'lane_max_lane_center_jump_ratio'
            ),
            'lane_max_lane_width_error_ratio': LaunchConfiguration(
                'lane_max_lane_width_error_ratio'
            ),
            'lane_max_marker_jump_ratio': LaunchConfiguration(
                'lane_max_marker_jump_ratio'
            ),
            'lane_yellow_hue_min': LaunchConfiguration(
                'lane_yellow_hue_min'
            ),
            'lane_yellow_hue_max': LaunchConfiguration(
                'lane_yellow_hue_max'
            ),
            'lane_yellow_lightness_threshold': LaunchConfiguration(
                'lane_yellow_lightness_threshold'
            ),
            'lane_yellow_saturation_threshold': LaunchConfiguration(
                'lane_yellow_saturation_threshold'
            ),
            'lane_publish_debug_images': LaunchConfiguration(
                'lane_publish_debug_images'
            ),
            'cmd_vel_topic': LaunchConfiguration('cmd_vel_topic'),
            'control_stop_override_duration': LaunchConfiguration(
                'control_stop_override_duration'
            ),
            'control_single_lane_speed': LaunchConfiguration(
                'control_single_lane_speed'
            ),
            'control_camera_offset': LaunchConfiguration(
                'control_camera_offset'
            ),
            'control_derivative_gain': LaunchConfiguration(
                'control_derivative_gain'
            ),
            'control_lane_search_enabled': LaunchConfiguration(
                'control_lane_search_enabled'
            ),
            'control_lane_search_timeout': LaunchConfiguration(
                'control_lane_search_timeout'
            ),
            'control_lane_search_angular_speed': LaunchConfiguration(
                'control_lane_search_angular_speed'
            ),
            'control_lane_search_phase_duration': LaunchConfiguration(
                'control_lane_search_phase_duration'
            ),
        }.items(),
    )

    return LaunchDescription(
        [
            use_sim_time_arg,
            enable_lane_arg,
            enable_detection_arg,
            enable_control_arg,
            enable_dataset_capture_arg,
            enable_camera_arg,
            camera_driver_arg,
            image_topic_arg,
            fishbot_framesize_arg,
            fishbot_quality_arg,
            fishbot_led_intensity_arg,
            fishbot_hmirror_arg,
            fishbot_vflip_arg,
            lane_roi_start_ratio_arg,
            lane_color_mode_arg,
            lane_white_percentile_arg,
            lane_lightness_threshold_arg,
            lane_grayscale_threshold_arg,
            lane_saturation_threshold_arg,
            lane_white_adaptive_block_size_arg,
            lane_white_adaptive_c_arg,
            lane_white_dark_floor_arg,
            lane_min_component_aspect_ratio_arg,
            lane_min_component_area_px_arg,
            lane_allow_single_marker_tracking_arg,
            lane_allow_locked_single_marker_recovery_arg,
            lane_min_lane_width_ratio_arg,
            lane_max_lane_width_ratio_arg,
            lane_initial_lane_width_ratio_arg,
            lane_min_pair_row_count_arg,
            lane_min_tracking_valid_streak_arg,
            lane_max_tracking_hold_frames_arg,
            lane_max_lane_center_jump_ratio_arg,
            lane_max_lane_width_error_ratio_arg,
            lane_max_marker_jump_ratio_arg,
            lane_yellow_hue_min_arg,
            lane_yellow_hue_max_arg,
            lane_yellow_lightness_threshold_arg,
            lane_yellow_saturation_threshold_arg,
            lane_publish_debug_images_arg,
            cmd_vel_topic_arg,
            control_stop_override_duration_arg,
            control_single_lane_speed_arg,
            control_camera_offset_arg,
            control_derivative_gain_arg,
            control_lane_search_enabled_arg,
            control_lane_search_timeout_arg,
            control_lane_search_angular_speed_arg,
            control_lane_search_phase_duration_arg,
            enable_micro_ros_agent_arg,
            micro_ros_transport_arg,
            micro_ros_port_arg,
            micro_ros_agent_node,
            include_padbot_upper,
        ]
    )
