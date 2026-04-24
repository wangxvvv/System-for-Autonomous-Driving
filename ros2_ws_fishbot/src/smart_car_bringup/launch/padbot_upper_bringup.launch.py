from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (
    EnvironmentVariable,
    LaunchConfiguration,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    default_dataset_output_dir = str(
        Path.home() / 'smart_car_datasets' / 'raw_capture'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use the simulation clock if another machine provides /clock.',
    )
    enable_lane_arg = DeclareLaunchArgument(
        'enable_lane',
        default_value='true',
        description='Start the lane detection node on the upper machine.',
    )
    enable_detection_arg = DeclareLaunchArgument(
        'enable_detection',
        default_value='true',
        description='Start the environment detection node on the upper machine.',
    )
    enable_control_arg = DeclareLaunchArgument(
        'enable_control',
        default_value='true',
        description='Start the behavior controller node on the upper machine.',
    )
    enable_dataset_capture_arg = DeclareLaunchArgument(
        'enable_dataset_capture',
        default_value='false',
        description='Optionally save labeled camera frames on the upper machine.',
    )
    enable_camera_arg = DeclareLaunchArgument(
        'enable_camera',
        default_value=EnvironmentVariable(
            'SMART_CAR_ENABLE_CAMERA',
            default_value='false',
        ),
        description='Start the configured camera driver on the upper machine.',
    )
    camera_driver_arg = DeclareLaunchArgument(
        'camera_driver',
        default_value=EnvironmentVariable(
            'SMART_CAR_CAMERA_DRIVER',
            default_value='usb',
        ),
        description='Camera driver mode: fishbot or usb.',
    )
    image_topic_arg = DeclareLaunchArgument(
        'image_topic',
        default_value=EnvironmentVariable(
            'SMART_CAR_IMAGE_TOPIC',
            default_value='/camera/image_raw',
        ),
        description='Camera topic consumed by the perception nodes.',
    )
    camera_device_index_arg = DeclareLaunchArgument(
        'camera_device_index',
        default_value=EnvironmentVariable(
            'SMART_CAR_CAMERA_DEVICE_INDEX',
            default_value='0',
        ),
        description='USB camera device index passed to OpenCV VideoCapture.',
    )
    camera_frame_width_arg = DeclareLaunchArgument(
        'camera_frame_width',
        default_value=EnvironmentVariable(
            'SMART_CAR_CAMERA_WIDTH',
            default_value='640',
        ),
        description='Requested USB camera frame width.',
    )
    camera_frame_height_arg = DeclareLaunchArgument(
        'camera_frame_height',
        default_value=EnvironmentVariable(
            'SMART_CAR_CAMERA_HEIGHT',
            default_value='480',
        ),
        description='Requested USB camera frame height.',
    )
    camera_fps_arg = DeclareLaunchArgument(
        'camera_fps',
        default_value=EnvironmentVariable(
            'SMART_CAR_CAMERA_FPS',
            default_value='30.0',
        ),
        description='Requested USB camera publish rate.',
    )
    camera_frame_id_arg = DeclareLaunchArgument(
        'camera_frame_id',
        default_value=EnvironmentVariable(
            'SMART_CAR_CAMERA_FRAME_ID',
            default_value='camera_frame',
        ),
        description='frame_id stamped on outgoing camera images.',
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
            default_value='3',
        ),
        description='How many consecutive stable frames are required before steering.',
    )
    lane_max_tracking_hold_frames_arg = DeclareLaunchArgument(
        'lane_max_tracking_hold_frames',
        default_value=EnvironmentVariable(
            'SMART_CAR_LANE_MAX_TRACKING_HOLD_FRAMES',
            default_value='4',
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
    environment_topic_arg = DeclareLaunchArgument(
        'environment_topic',
        default_value='/perception/environment_label',
        description='Environment label topic shared by detection and control.',
    )
    cmd_vel_topic_arg = DeclareLaunchArgument(
        'cmd_vel_topic',
        default_value='/cmd_vel',
        description='Velocity topic consumed by the remote padbot base.',
    )
    environment_default_label_arg = DeclareLaunchArgument(
        'environment_default_label',
        default_value=EnvironmentVariable(
            'SMART_CAR_ENVIRONMENT_DEFAULT_LABEL',
            default_value='road',
        ),
        description='Default environment label published on clear road.',
    )
    environment_stop_label_arg = DeclareLaunchArgument(
        'environment_stop_label',
        default_value=EnvironmentVariable(
            'SMART_CAR_ENVIRONMENT_STOP_LABEL',
            default_value='stop_object',
        ),
        description='Environment label that should trigger a stop event.',
    )
    environment_slow_label_arg = DeclareLaunchArgument(
        'environment_slow_label',
        default_value=EnvironmentVariable(
            'SMART_CAR_ENVIRONMENT_SLOW_LABEL',
            default_value='slow_object',
        ),
        description='Environment label that should trigger a slow event.',
    )
    detection_mode_arg = DeclareLaunchArgument(
        'detection_mode',
        default_value=EnvironmentVariable(
            'SMART_CAR_DETECTION_MODE',
            default_value='mock',
        ),
        description='Environment detector mode: mock or yolo.',
    )
    detection_model_path_arg = DeclareLaunchArgument(
        'detection_model_path',
        default_value=EnvironmentVariable(
            'SMART_CAR_DETECTION_MODEL_PATH',
            default_value='',
        ),
        description='Absolute path to the YOLO .pt model file.',
    )
    detection_confidence_threshold_arg = DeclareLaunchArgument(
        'detection_confidence_threshold',
        default_value=EnvironmentVariable(
            'SMART_CAR_DETECTION_CONFIDENCE_THRESHOLD',
            default_value='0.5',
        ),
        description='Minimum detection confidence used by the environment detector.',
    )
    detection_min_confirmed_frames_arg = DeclareLaunchArgument(
        'detection_min_confirmed_frames',
        default_value=EnvironmentVariable(
            'SMART_CAR_DETECTION_MIN_CONFIRMED_FRAMES',
            default_value='2',
        ),
        description='Consecutive frames required before publishing a non-road label.',
    )
    detection_max_inference_fps_arg = DeclareLaunchArgument(
        'detection_max_inference_fps',
        default_value=EnvironmentVariable(
            'SMART_CAR_DETECTION_MAX_INFERENCE_FPS',
            default_value='0.0',
        ),
        description='Maximum YOLO inference rate. 0 means run on every frame.',
    )
    detection_stop_class_name_arg = DeclareLaunchArgument(
        'detection_stop_class_name',
        default_value=EnvironmentVariable(
            'SMART_CAR_DETECTION_STOP_CLASS_NAME',
            default_value='stop_object',
        ),
        description='YOLO class name that should trigger a stop event.',
    )
    detection_slow_class_name_arg = DeclareLaunchArgument(
        'detection_slow_class_name',
        default_value=EnvironmentVariable(
            'SMART_CAR_DETECTION_SLOW_CLASS_NAME',
            default_value='slow_object',
        ),
        description='YOLO class name that should trigger a slow event.',
    )
    detection_publish_debug_status_arg = DeclareLaunchArgument(
        'detection_publish_debug_status',
        default_value=EnvironmentVariable(
            'SMART_CAR_DETECTION_PUBLISH_DEBUG_STATUS',
            default_value='true',
        ),
        description='Publish environment detection status strings.',
    )
    detection_publish_debug_overlay_arg = DeclareLaunchArgument(
        'detection_publish_debug_overlay',
        default_value=EnvironmentVariable(
            'SMART_CAR_DETECTION_PUBLISH_DEBUG_OVERLAY',
            default_value='false',
        ),
        description='Publish environment detection debug overlay images.',
    )
    dataset_output_dir_arg = DeclareLaunchArgument(
        'dataset_output_dir',
        default_value=EnvironmentVariable(
            'SMART_CAR_DATASET_OUTPUT_DIR',
            default_value=default_dataset_output_dir,
        ),
        description='Directory used by the dataset capture node.',
    )
    dataset_capture_interval_arg = DeclareLaunchArgument(
        'dataset_capture_interval',
        default_value=EnvironmentVariable(
            'SMART_CAR_DATASET_CAPTURE_INTERVAL',
            default_value='1.0',
        ),
        description='Capture interval in seconds for the dataset capture node.',
    )
    dataset_image_format_arg = DeclareLaunchArgument(
        'dataset_image_format',
        default_value=EnvironmentVariable(
            'SMART_CAR_DATASET_IMAGE_FORMAT',
            default_value='png',
        ),
        description='Image format used by the dataset capture node.',
    )
    dataset_use_environment_subdirs_arg = DeclareLaunchArgument(
        'dataset_use_environment_subdirs',
        default_value=EnvironmentVariable(
            'SMART_CAR_DATASET_USE_ENVIRONMENT_SUBDIRS',
            default_value='true',
        ),
        description='Store captured images under per-label subdirectories.',
    )
    control_base_speed_arg = DeclareLaunchArgument(
        'control_base_speed',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_BASE_SPEED',
            default_value='0.12',
        ),
        description='Nominal forward speed used by the behavior controller.',
    )
    control_slow_speed_arg = DeclareLaunchArgument(
        'control_slow_speed',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_SLOW_SPEED',
            default_value='0.06',
        ),
        description='Reduced forward speed used during slow-environment events.',
    )
    control_stop_override_duration_arg = DeclareLaunchArgument(
        'control_stop_override_duration',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_STOP_OVERRIDE_DURATION',
            default_value='10.0',
        ),
        description='Seconds to keep the robot stopped after a stop event.',
    )
    control_single_lane_speed_arg = DeclareLaunchArgument(
        'control_single_lane_speed',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_SINGLE_LANE_SPEED',
            default_value='0.08',
        ),
        description='Reduced forward speed used when only one lane boundary is stable.',
    )
    control_max_angular_speed_arg = DeclareLaunchArgument(
        'control_max_angular_speed',
        default_value=EnvironmentVariable(
            'SMART_CAR_CONTROL_MAX_ANGULAR_SPEED',
            default_value='1.0',
        ),
        description='Angular speed clamp used by the behavior controller.',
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

    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_lane = LaunchConfiguration('enable_lane')
    enable_detection = LaunchConfiguration('enable_detection')
    enable_control = LaunchConfiguration('enable_control')
    enable_dataset_capture = LaunchConfiguration('enable_dataset_capture')
    enable_camera = LaunchConfiguration('enable_camera')
    camera_driver = LaunchConfiguration('camera_driver')
    image_topic = LaunchConfiguration('image_topic')
    camera_device_index = LaunchConfiguration('camera_device_index')
    camera_frame_width = LaunchConfiguration('camera_frame_width')
    camera_frame_height = LaunchConfiguration('camera_frame_height')
    camera_fps = LaunchConfiguration('camera_fps')
    camera_frame_id = LaunchConfiguration('camera_frame_id')
    fishbot_framesize = LaunchConfiguration('fishbot_framesize')
    fishbot_quality = LaunchConfiguration('fishbot_quality')
    fishbot_led_intensity = LaunchConfiguration('fishbot_led_intensity')
    fishbot_hmirror = LaunchConfiguration('fishbot_hmirror')
    fishbot_vflip = LaunchConfiguration('fishbot_vflip')
    lane_roi_start_ratio = LaunchConfiguration('lane_roi_start_ratio')
    lane_color_mode = LaunchConfiguration('lane_color_mode')
    lane_allow_single_marker_tracking = LaunchConfiguration(
        'lane_allow_single_marker_tracking'
    )
    lane_allow_locked_single_marker_recovery = LaunchConfiguration(
        'lane_allow_locked_single_marker_recovery'
    )
    lane_min_lane_width_ratio = LaunchConfiguration(
        'lane_min_lane_width_ratio'
    )
    lane_max_lane_width_ratio = LaunchConfiguration(
        'lane_max_lane_width_ratio'
    )
    lane_initial_lane_width_ratio = LaunchConfiguration(
        'lane_initial_lane_width_ratio'
    )
    lane_min_pair_row_count = LaunchConfiguration(
        'lane_min_pair_row_count'
    )
    lane_min_tracking_valid_streak = LaunchConfiguration(
        'lane_min_tracking_valid_streak'
    )
    lane_max_tracking_hold_frames = LaunchConfiguration(
        'lane_max_tracking_hold_frames'
    )
    lane_max_lane_center_jump_ratio = LaunchConfiguration(
        'lane_max_lane_center_jump_ratio'
    )
    lane_max_lane_width_error_ratio = LaunchConfiguration(
        'lane_max_lane_width_error_ratio'
    )
    lane_max_marker_jump_ratio = LaunchConfiguration(
        'lane_max_marker_jump_ratio'
    )
    lane_yellow_hue_min = LaunchConfiguration('lane_yellow_hue_min')
    lane_yellow_hue_max = LaunchConfiguration('lane_yellow_hue_max')
    lane_yellow_lightness_threshold = LaunchConfiguration(
        'lane_yellow_lightness_threshold'
    )
    lane_yellow_saturation_threshold = LaunchConfiguration(
        'lane_yellow_saturation_threshold'
    )
    lane_white_percentile = LaunchConfiguration('lane_white_percentile')
    lane_lightness_threshold = LaunchConfiguration(
        'lane_lightness_threshold'
    )
    lane_grayscale_threshold = LaunchConfiguration(
        'lane_grayscale_threshold'
    )
    lane_saturation_threshold = LaunchConfiguration(
        'lane_saturation_threshold'
    )
    lane_white_adaptive_block_size = LaunchConfiguration(
        'lane_white_adaptive_block_size'
    )
    lane_white_adaptive_c = LaunchConfiguration('lane_white_adaptive_c')
    lane_white_dark_floor = LaunchConfiguration('lane_white_dark_floor')
    lane_min_component_aspect_ratio = LaunchConfiguration(
        'lane_min_component_aspect_ratio'
    )
    lane_min_component_area_px = LaunchConfiguration(
        'lane_min_component_area_px'
    )
    lane_publish_debug_images = LaunchConfiguration(
        'lane_publish_debug_images'
    )
    environment_topic = LaunchConfiguration('environment_topic')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    environment_default_label = LaunchConfiguration(
        'environment_default_label'
    )
    environment_stop_label = LaunchConfiguration('environment_stop_label')
    environment_slow_label = LaunchConfiguration('environment_slow_label')
    detection_mode = LaunchConfiguration('detection_mode')
    detection_model_path = LaunchConfiguration('detection_model_path')
    detection_confidence_threshold = LaunchConfiguration(
        'detection_confidence_threshold'
    )
    detection_min_confirmed_frames = LaunchConfiguration(
        'detection_min_confirmed_frames'
    )
    detection_max_inference_fps = LaunchConfiguration(
        'detection_max_inference_fps'
    )
    detection_stop_class_name = LaunchConfiguration(
        'detection_stop_class_name'
    )
    detection_slow_class_name = LaunchConfiguration(
        'detection_slow_class_name'
    )
    detection_publish_debug_status = LaunchConfiguration(
        'detection_publish_debug_status'
    )
    detection_publish_debug_overlay = LaunchConfiguration(
        'detection_publish_debug_overlay'
    )
    dataset_output_dir = LaunchConfiguration('dataset_output_dir')
    dataset_capture_interval = LaunchConfiguration(
        'dataset_capture_interval'
    )
    dataset_image_format = LaunchConfiguration('dataset_image_format')
    dataset_use_environment_subdirs = LaunchConfiguration(
        'dataset_use_environment_subdirs'
    )
    control_base_speed = LaunchConfiguration('control_base_speed')
    control_slow_speed = LaunchConfiguration('control_slow_speed')
    control_stop_override_duration = LaunchConfiguration(
        'control_stop_override_duration'
    )
    control_single_lane_speed = LaunchConfiguration(
        'control_single_lane_speed'
    )
    control_max_angular_speed = LaunchConfiguration(
        'control_max_angular_speed'
    )
    control_camera_offset = LaunchConfiguration('control_camera_offset')
    control_derivative_gain = LaunchConfiguration(
        'control_derivative_gain'
    )
    control_lane_search_enabled = LaunchConfiguration(
        'control_lane_search_enabled'
    )
    control_lane_search_timeout = LaunchConfiguration(
        'control_lane_search_timeout'
    )
    control_lane_search_angular_speed = LaunchConfiguration(
        'control_lane_search_angular_speed'
    )
    control_lane_search_phase_duration = LaunchConfiguration(
        'control_lane_search_phase_duration'
    )

    camera_node = Node(
        package='smart_car_bringup',
        executable='usb_camera_node',
        name='usb_camera_node',
        output='screen',
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    enable_camera,
                    "' == 'true' and '",
                    camera_driver,
                    "' == 'usb'",
                ]
            )
        ),
        parameters=[
            {'use_sim_time': use_sim_time},
            {'image_topic': image_topic},
            {
                'device_index': ParameterValue(
                    camera_device_index,
                    value_type=int,
                )
            },
            {
                'frame_width': ParameterValue(
                    camera_frame_width,
                    value_type=int,
                )
            },
            {
                'frame_height': ParameterValue(
                    camera_frame_height,
                    value_type=int,
                )
            },
            {
                'fps': ParameterValue(
                    camera_fps,
                    value_type=float,
                )
            },
            {
                'frame_id': ParameterValue(
                    camera_frame_id,
                    value_type=str,
                )
            },
        ],
    )

    fishbot_camera_node = Node(
        package='fishbot_camera',
        executable='camera_driver',
        name='fishbot_camera',
        output='screen',
        condition=IfCondition(
            PythonExpression(
                [
                    "'",
                    enable_camera,
                    "' == 'true' and '",
                    camera_driver,
                    "' == 'fishbot'",
                ]
            )
        ),
        parameters=[
            {
                'framesize': ParameterValue(
                    fishbot_framesize,
                    value_type=int,
                )
            },
            {
                'quality': ParameterValue(
                    fishbot_quality,
                    value_type=int,
                )
            },
            {
                'led_intensity': ParameterValue(
                    fishbot_led_intensity,
                    value_type=int,
                )
            },
            {
                'hmirror': ParameterValue(
                    fishbot_hmirror,
                    value_type=int,
                )
            },
            {
                'vflip': ParameterValue(
                    fishbot_vflip,
                    value_type=int,
                )
            },
        ],
        remappings=[
            ('fishbot_camera_raw', image_topic),
        ],
    )

    lane_node = Node(
        package='smart_car_lane',
        executable='lane_detector_node',
        name='lane_detector_node',
        output='screen',
        condition=IfCondition(enable_lane),
        parameters=[
            {'use_sim_time': use_sim_time},
            {'image_topic': image_topic},
            {
                'roi_start_ratio': ParameterValue(
                    lane_roi_start_ratio,
                    value_type=float,
                )
            },
            {
                'lane_color_mode': ParameterValue(
                    lane_color_mode,
                    value_type=str,
                )
            },
            {
                'allow_single_marker_tracking': ParameterValue(
                    lane_allow_single_marker_tracking,
                    value_type=bool,
                )
            },
            {
                'allow_locked_single_marker_recovery': ParameterValue(
                    lane_allow_locked_single_marker_recovery,
                    value_type=bool,
                )
            },
            {
                'min_lane_width_ratio': ParameterValue(
                    lane_min_lane_width_ratio,
                    value_type=float,
                )
            },
            {
                'max_lane_width_ratio': ParameterValue(
                    lane_max_lane_width_ratio,
                    value_type=float,
                )
            },
            {
                'initial_lane_width_ratio': ParameterValue(
                    lane_initial_lane_width_ratio,
                    value_type=float,
                )
            },
            {
                'min_pair_row_count': ParameterValue(
                    lane_min_pair_row_count,
                    value_type=int,
                )
            },
            {
                'min_tracking_valid_streak': ParameterValue(
                    lane_min_tracking_valid_streak,
                    value_type=int,
                )
            },
            {
                'max_tracking_hold_frames': ParameterValue(
                    lane_max_tracking_hold_frames,
                    value_type=int,
                )
            },
            {
                'max_lane_center_jump_ratio': ParameterValue(
                    lane_max_lane_center_jump_ratio,
                    value_type=float,
                )
            },
            {
                'max_lane_width_error_ratio': ParameterValue(
                    lane_max_lane_width_error_ratio,
                    value_type=float,
                )
            },
            {
                'max_marker_jump_ratio': ParameterValue(
                    lane_max_marker_jump_ratio,
                    value_type=float,
                )
            },
            {
                'white_percentile': ParameterValue(
                    lane_white_percentile,
                    value_type=float,
                )
            },
            {
                'white_adaptive_block_size': ParameterValue(
                    lane_white_adaptive_block_size,
                    value_type=int,
                )
            },
            {
                'white_adaptive_c': ParameterValue(
                    lane_white_adaptive_c,
                    value_type=int,
                )
            },
            {
                'white_dark_floor': ParameterValue(
                    lane_white_dark_floor,
                    value_type=int,
                )
            },
            {
                'lightness_threshold': ParameterValue(
                    lane_lightness_threshold,
                    value_type=int,
                )
            },
            {
                'grayscale_threshold': ParameterValue(
                    lane_grayscale_threshold,
                    value_type=int,
                )
            },
            {
                'saturation_threshold': ParameterValue(
                    lane_saturation_threshold,
                    value_type=int,
                )
            },
            {
                'min_component_aspect_ratio': ParameterValue(
                    lane_min_component_aspect_ratio,
                    value_type=float,
                )
            },
            {
                'min_component_area_px': ParameterValue(
                    lane_min_component_area_px,
                    value_type=int,
                )
            },
            {
                'yellow_hue_min': ParameterValue(
                    lane_yellow_hue_min,
                    value_type=int,
                )
            },
            {
                'yellow_hue_max': ParameterValue(
                    lane_yellow_hue_max,
                    value_type=int,
                )
            },
            {
                'yellow_lightness_threshold': ParameterValue(
                    lane_yellow_lightness_threshold,
                    value_type=int,
                )
            },
            {
                'yellow_saturation_threshold': ParameterValue(
                    lane_yellow_saturation_threshold,
                    value_type=int,
                )
            },
            {
                'publish_debug_images': ParameterValue(
                    lane_publish_debug_images,
                    value_type=bool,
                )
            },
        ],
    )

    detection_node = Node(
        package='smart_car_detection',
        executable='environment_detector_node',
        name='environment_detector_node',
        output='screen',
        condition=IfCondition(enable_detection),
        parameters=[
            {'use_sim_time': use_sim_time},
            {'image_topic': image_topic},
            {'environment_topic': environment_topic},
            {
                'default_label': ParameterValue(
                    environment_default_label,
                    value_type=str,
                )
            },
            {
                'stop_label': ParameterValue(
                    environment_stop_label,
                    value_type=str,
                )
            },
            {
                'slow_label': ParameterValue(
                    environment_slow_label,
                    value_type=str,
                )
            },
            {
                'detector_mode': ParameterValue(
                    detection_mode,
                    value_type=str,
                )
            },
            {
                'model_path': ParameterValue(
                    detection_model_path,
                    value_type=str,
                )
            },
            {
                'confidence_threshold': ParameterValue(
                    detection_confidence_threshold,
                    value_type=float,
                )
            },
            {
                'min_confirmed_frames': ParameterValue(
                    detection_min_confirmed_frames,
                    value_type=int,
                )
            },
            {
                'max_inference_fps': ParameterValue(
                    detection_max_inference_fps,
                    value_type=float,
                )
            },
            {
                'stop_class_name': ParameterValue(
                    detection_stop_class_name,
                    value_type=str,
                )
            },
            {
                'slow_class_name': ParameterValue(
                    detection_slow_class_name,
                    value_type=str,
                )
            },
            {
                'publish_debug_status': ParameterValue(
                    detection_publish_debug_status,
                    value_type=bool,
                )
            },
            {
                'publish_debug_overlay': ParameterValue(
                    detection_publish_debug_overlay,
                    value_type=bool,
                )
            },
        ],
    )

    control_node = Node(
        package='smart_car_control',
        executable='behavior_controller_node',
        name='behavior_controller_node',
        output='screen',
        condition=IfCondition(enable_control),
        parameters=[
            {'use_sim_time': use_sim_time},
            {'cmd_vel_topic': cmd_vel_topic},
            {'environment_topic': environment_topic},
            {
                'base_speed': ParameterValue(
                    control_base_speed,
                    value_type=float,
                )
            },
            {
                'slow_speed': ParameterValue(
                    control_slow_speed,
                    value_type=float,
                )
            },
            {
                'stop_override_duration': ParameterValue(
                    control_stop_override_duration,
                    value_type=float,
                )
            },
            {
                'single_lane_speed': ParameterValue(
                    control_single_lane_speed,
                    value_type=float,
                )
            },
            {
                'max_angular_speed': ParameterValue(
                    control_max_angular_speed,
                    value_type=float,
                )
            },
            {
                'camera_offset': ParameterValue(
                    control_camera_offset,
                    value_type=float,
                )
            },
            {
                'derivative_gain': ParameterValue(
                    control_derivative_gain,
                    value_type=float,
                )
            },
            {
                'lane_search_enabled': ParameterValue(
                    control_lane_search_enabled,
                    value_type=bool,
                )
            },
            {
                'lane_search_timeout': ParameterValue(
                    control_lane_search_timeout,
                    value_type=float,
                )
            },
            {
                'lane_search_angular_speed': ParameterValue(
                    control_lane_search_angular_speed,
                    value_type=float,
                )
            },
            {
                'lane_search_phase_duration': ParameterValue(
                    control_lane_search_phase_duration,
                    value_type=float,
                )
            },
            {
                'default_environment_label': ParameterValue(
                    environment_default_label,
                    value_type=str,
                )
            },
            {
                'stop_environment_label': ParameterValue(
                    environment_stop_label,
                    value_type=str,
                )
            },
            {
                'slow_environment_label': ParameterValue(
                    environment_slow_label,
                    value_type=str,
                )
            },
        ],
    )

    dataset_capture_node = Node(
        package='smart_car_detection',
        executable='dataset_capture_node',
        name='dataset_capture_node',
        output='screen',
        condition=IfCondition(enable_dataset_capture),
        parameters=[
            {'use_sim_time': use_sim_time},
            {'image_topic': image_topic},
            {'environment_topic': environment_topic},
            {
                'output_dir': ParameterValue(
                    dataset_output_dir,
                    value_type=str,
                )
            },
            {
                'capture_interval_sec': ParameterValue(
                    dataset_capture_interval,
                    value_type=float,
                )
            },
            {
                'image_format': ParameterValue(
                    dataset_image_format,
                    value_type=str,
                )
            },
            {
                'use_environment_subdirs': ParameterValue(
                    dataset_use_environment_subdirs,
                    value_type=bool,
                )
            },
            {
                'default_environment_label': ParameterValue(
                    environment_default_label,
                    value_type=str,
                )
            },
        ],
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
            camera_device_index_arg,
            camera_frame_width_arg,
            camera_frame_height_arg,
            camera_fps_arg,
            camera_frame_id_arg,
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
            environment_topic_arg,
            cmd_vel_topic_arg,
            environment_default_label_arg,
            environment_stop_label_arg,
            environment_slow_label_arg,
            detection_mode_arg,
            detection_model_path_arg,
            detection_confidence_threshold_arg,
            detection_min_confirmed_frames_arg,
            detection_max_inference_fps_arg,
            detection_stop_class_name_arg,
            detection_slow_class_name_arg,
            detection_publish_debug_status_arg,
            detection_publish_debug_overlay_arg,
            dataset_output_dir_arg,
            dataset_capture_interval_arg,
            dataset_image_format_arg,
            dataset_use_environment_subdirs_arg,
            control_base_speed_arg,
            control_slow_speed_arg,
            control_stop_override_duration_arg,
            control_single_lane_speed_arg,
            control_max_angular_speed_arg,
            control_camera_offset_arg,
            control_derivative_gain_arg,
            control_lane_search_enabled_arg,
            control_lane_search_timeout_arg,
            control_lane_search_angular_speed_arg,
            control_lane_search_phase_duration_arg,
            camera_node,
            fishbot_camera_node,
            lane_node,
            detection_node,
            control_node,
            dataset_capture_node,
        ]
    )
