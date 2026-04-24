from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


CAUTIOUS_LABELS = {'crosswalk', 'curve', 'intersection', 'obstacle'}
DEFAULT_ENVIRONMENT_LABEL = 'road'
STOP_OBJECT_LABEL = 'stop_object'
SLOW_OBJECT_LABEL = 'slow_object'
ENVIRONMENT_OVERRIDE_LABELS = {
    STOP_OBJECT_LABEL,
    SLOW_OBJECT_LABEL,
}
DOUBLE_LANE_STATE = 'double'
LEFT_ONLY_LANE_STATE = 'left_only'
RIGHT_ONLY_LANE_STATE = 'right_only'
LOST_LANE_STATE = 'lost'
SINGLE_LANE_STATES = {
    LEFT_ONLY_LANE_STATE,
    RIGHT_ONLY_LANE_STATE,
}


@dataclass(frozen=True)
class BehaviorControllerConfig:
    base_speed: float = 0.2
    slow_speed: float = 0.1
    single_lane_speed: float = 0.12
    steering_gain: float = 0.8
    heading_gain: float = 0.55
    preview_gain: float = 0.45
    derivative_gain: float = 0.18
    max_angular_speed: float = 1.5
    steering_slowdown_gain: float = 0.82
    min_speed_scale: float = 0.35
    lane_timeout_sec: float = 0.5
    lane_reacquire_speed: float = 0.02
    lane_reacquire_timeout_sec: float = 0.8
    lane_reacquire_max_abs_tracking_error: float = 0.10
    lane_search_enabled: bool = True
    lane_search_timeout_sec: float = 0.0
    lane_search_angular_speed: float = 0.22
    lane_search_phase_duration_sec: float = 0.8
    camera_offset: float = 0.0
    offset_deadband: float = 0.015
    heading_deadband: float = 0.025
    preview_deadband: float = 0.02
    centering_bias_gain: float = 0.04
    centering_bias_limit: float = 0.04
    centering_bias_decay: float = 0.92
    straight_heading_threshold: float = 0.18
    angular_step_limit: float = 0.12
    centered_preview_offset_threshold: float = 0.05
    centered_preview_excess_threshold: float = 0.10
    centered_preview_gain_scale: float = 0.45
    opposing_heading_scale: float = 0.2
    opposing_preview_scale: float = 0.1
    opposing_offset_threshold: float = 0.05
    curve_outward_bias_gain: float = 0.04
    curve_outward_bias_limit: float = 0.045
    curve_outward_bias_threshold: float = 0.08
    curve_speed_slowdown_gain: float = 0.22
    single_lane_max_abs_offset: float = 0.35
    single_lane_steering_gain_scale: float = 0.60
    single_lane_heading_gain_scale: float = 0.0
    single_lane_preview_gain_scale: float = 0.0
    center_settle_offset_threshold: float = 0.035
    center_settle_heading_threshold: float = 0.060
    center_settle_preview_threshold: float = 0.080


@dataclass(frozen=True)
class ControlCommand:
    linear_speed: float
    angular_speed: float
    lane_available: bool
    search_active: bool = False
    lane_state: str = LOST_LANE_STATE
    tracking_error: Optional[float] = None


@dataclass(frozen=True)
class EnvironmentOverrideState:
    active_label: Optional[str] = None
    expires_at_sec: Optional[float] = None
    last_observed_label: str = DEFAULT_ENVIRONMENT_LABEL


def build_control_command(
    lane_offset: Optional[float],
    lane_heading_error: Optional[float],
    lane_preview_offset: Optional[float],
    lane_bias_correction: float,
    environment_label: str,
    lane_age_sec: Optional[float],
    config: BehaviorControllerConfig,
    lane_state: Optional[str] = None,
    previous_tracking_error: Optional[float] = None,
    lane_confirmed: bool = True,
) -> ControlCommand:
    normalized_lane_state = normalize_lane_state(lane_state)
    if lane_state is None and lane_offset is not None:
        normalized_lane_state = DOUBLE_LANE_STATE
    search_active = should_activate_lane_search(lane_age_sec, config)
    reacquire_speed = select_lane_reacquire_speed(
        lane_age_sec=lane_age_sec,
        search_active=search_active,
        previous_tracking_error=previous_tracking_error,
        config=config,
    )
    if lane_offset is None:
        return ControlCommand(
            reacquire_speed,
            0.0,
            False,
            search_active,
            lane_state=LOST_LANE_STATE,
        )

    if lane_age_sec is None:
        return ControlCommand(
            reacquire_speed,
            0.0,
            False,
            search_active,
            lane_state=LOST_LANE_STATE,
        )

    if lane_age_sec > config.lane_timeout_sec:
        return ControlCommand(
            reacquire_speed,
            0.0,
            False,
            search_active,
            lane_state=LOST_LANE_STATE,
        )

    target_speed = select_environment_speed(environment_label, config)
    preview_gain_scale = 1.0
    steering_gain = config.steering_gain
    heading_gain = config.heading_gain
    if not lane_confirmed:
        target_speed = min(target_speed, max(config.single_lane_speed, 0.0))
    if normalized_lane_state in SINGLE_LANE_STATES:
        target_speed = min(target_speed, max(config.single_lane_speed, 0.0))
        preview_gain_scale = max(config.single_lane_preview_gain_scale, 0.0)
        steering_gain *= max(config.single_lane_steering_gain_scale, 0.0)
        heading_gain *= max(config.single_lane_heading_gain_scale, 0.0)
    heading_error = (
        lane_heading_error if lane_heading_error is not None else 0.0
    )
    preview_offset = (
        lane_preview_offset
        if lane_preview_offset is not None
        else lane_offset
    )
    if normalized_lane_state in SINGLE_LANE_STATES:
        heading_error = 0.0
        preview_offset = lane_offset
    corrected_offset = (
        lane_offset + lane_bias_correction + config.camera_offset
    )
    corrected_preview_offset = preview_offset + config.camera_offset
    if (
        normalized_lane_state in SINGLE_LANE_STATES
        and abs(corrected_offset) > config.single_lane_max_abs_offset
    ):
        return ControlCommand(
            0.0,
            0.0,
            False,
            search_active,
            lane_state=normalized_lane_state,
        )
    filtered_offset = apply_deadband(
        corrected_offset,
        config.offset_deadband,
    )
    filtered_preview_offset = apply_deadband(
        corrected_preview_offset,
        config.preview_deadband,
    )
    filtered_heading_error = apply_deadband(
        heading_error,
        config.heading_deadband,
    )
    if should_settle_center_tracking(
        lane_state=normalized_lane_state,
        filtered_offset=filtered_offset,
        filtered_heading_error=filtered_heading_error,
        filtered_preview_offset=filtered_preview_offset,
        config=config,
    ):
        filtered_offset = 0.0
        filtered_heading_error = 0.0
        filtered_preview_offset = 0.0
    target_offset = blend_preview_offset(
        filtered_offset,
        filtered_preview_offset,
        config,
        preview_gain_scale=preview_gain_scale,
    )
    curve_outward_bias = compute_curve_outward_bias(
        filtered_offset,
        filtered_preview_offset,
        filtered_heading_error,
        config,
    )
    tracking_offset = target_offset + curve_outward_bias
    effective_heading_error = attenuate_heading_error(
        tracking_offset,
        filtered_heading_error,
        config,
    )
    speed_scale = compute_speed_scale(
        max(abs(filtered_offset), abs(tracking_offset)),
        effective_heading_error,
        filtered_preview_offset,
        config,
    )
    error_delta = 0.0
    if previous_tracking_error is not None:
        error_delta = tracking_offset - previous_tracking_error
    angular_speed = clamp(
        -(
            steering_gain * tracking_offset
            + heading_gain * effective_heading_error
            + config.derivative_gain * error_delta
        ),
        config.max_angular_speed,
    )
    return ControlCommand(
        linear_speed=target_speed * speed_scale,
        angular_speed=angular_speed,
        lane_available=True,
        search_active=False,
        lane_state=normalized_lane_state,
        tracking_error=tracking_offset,
    )


def should_activate_lane_search(
    lane_age_sec: Optional[float],
    config: BehaviorControllerConfig,
) -> bool:
    if not config.lane_search_enabled:
        return False

    if lane_age_sec is None:
        return True

    search_timeout_sec = max(config.lane_search_timeout_sec, 0.0)
    if search_timeout_sec == 0.0:
        return True
    return lane_age_sec <= search_timeout_sec


def select_lane_reacquire_speed(
    lane_age_sec: Optional[float],
    search_active: bool,
    previous_tracking_error: Optional[float],
    config: BehaviorControllerConfig,
) -> float:
    if not search_active:
        return 0.0
    if lane_age_sec is None:
        return 0.0
    if previous_tracking_error is None:
        return 0.0
    if (
        abs(previous_tracking_error)
        > max(config.lane_reacquire_max_abs_tracking_error, 0.0)
    ):
        return 0.0

    reacquire_timeout_sec = max(config.lane_reacquire_timeout_sec, 0.0)
    if reacquire_timeout_sec == 0.0 or lane_age_sec <= reacquire_timeout_sec:
        requested_speed = max(config.lane_reacquire_speed, 0.0)
        safe_speed_cap = max(
            min(config.base_speed * 0.4, config.single_lane_speed),
            0.0,
        )
        if safe_speed_cap <= 0.0:
            return 0.0
        return min(requested_speed, safe_speed_cap)
    return 0.0


def select_lane_search_direction(
    lane_offset: Optional[float],
    lane_preview_offset: Optional[float],
    lane_heading_error: Optional[float],
    fallback_direction: float = 1.0,
) -> float:
    for signal in (
        lane_preview_offset,
        lane_offset,
        lane_heading_error,
    ):
        if signal is None or abs(signal) < 1e-6:
            continue
        direction = -np_sign(signal)
        if direction != 0.0:
            return direction

    preserved_direction = np_sign(fallback_direction)
    if preserved_direction != 0.0:
        return preserved_direction
    return 1.0


def select_environment_speed(
    environment_label: str,
    config: BehaviorControllerConfig,
) -> float:
    if normalize_environment_label(environment_label) in CAUTIOUS_LABELS:
        return config.slow_speed
    return config.base_speed


def normalize_environment_label(environment_label: Optional[str]) -> str:
    if environment_label is None:
        return DEFAULT_ENVIRONMENT_LABEL

    normalized_label = environment_label.strip()
    if not normalized_label:
        return DEFAULT_ENVIRONMENT_LABEL
    return normalized_label


def normalize_lane_state(lane_state: Optional[str]) -> str:
    if lane_state is None:
        return LOST_LANE_STATE

    normalized_state = lane_state.strip()
    if normalized_state == DOUBLE_LANE_STATE:
        return DOUBLE_LANE_STATE
    if normalized_state == LEFT_ONLY_LANE_STATE:
        return LEFT_ONLY_LANE_STATE
    if normalized_state == RIGHT_ONLY_LANE_STATE:
        return RIGHT_ONLY_LANE_STATE
    return LOST_LANE_STATE


def update_environment_override_state(
    previous_state: EnvironmentOverrideState,
    environment_label: Optional[str],
    now_sec: float,
    stop_duration_sec: float,
    slow_duration_sec: float,
) -> EnvironmentOverrideState:
    state = expire_environment_override_state(previous_state, now_sec)
    normalized_label = normalize_environment_label(environment_label)
    should_trigger = (
        normalized_label in ENVIRONMENT_OVERRIDE_LABELS
        and normalized_label != previous_state.last_observed_label
    )
    active_label = state.active_label
    expires_at_sec = state.expires_at_sec

    if should_trigger:
        trigger_duration_sec = select_environment_override_duration(
            normalized_label,
            stop_duration_sec,
            slow_duration_sec,
        )
        if (
            trigger_duration_sec > 0.0
            and environment_override_priority(normalized_label)
            > environment_override_priority(active_label)
        ):
            active_label = normalized_label
            expires_at_sec = now_sec + trigger_duration_sec

    return EnvironmentOverrideState(
        active_label=active_label,
        expires_at_sec=expires_at_sec,
        last_observed_label=normalized_label,
    )


def expire_environment_override_state(
    state: EnvironmentOverrideState,
    now_sec: float,
) -> EnvironmentOverrideState:
    if state.expires_at_sec is None or now_sec < state.expires_at_sec:
        return state

    return EnvironmentOverrideState(
        active_label=None,
        expires_at_sec=None,
        last_observed_label=state.last_observed_label,
    )


def select_environment_override_duration(
    environment_label: str,
    stop_duration_sec: float,
    slow_duration_sec: float,
) -> float:
    if environment_label == STOP_OBJECT_LABEL:
        return stop_duration_sec
    if environment_label == SLOW_OBJECT_LABEL:
        return slow_duration_sec
    return 0.0


def environment_override_priority(
    environment_label: Optional[str],
) -> int:
    if environment_label == STOP_OBJECT_LABEL:
        return 2
    if environment_label == SLOW_OBJECT_LABEL:
        return 1
    return 0


def apply_environment_override(
    command: ControlCommand,
    active_override_label: Optional[str],
    config: BehaviorControllerConfig,
) -> ControlCommand:
    if active_override_label == STOP_OBJECT_LABEL:
        return ControlCommand(
            linear_speed=0.0,
            angular_speed=0.0,
            lane_available=False,
            search_active=False,
            lane_state=command.lane_state,
        )
    if active_override_label == SLOW_OBJECT_LABEL:
        return ControlCommand(
            linear_speed=min(command.linear_speed, config.slow_speed),
            angular_speed=command.angular_speed,
            lane_available=command.lane_available,
            search_active=command.search_active,
            lane_state=command.lane_state,
            tracking_error=command.tracking_error,
        )
    return command


def compute_speed_scale(
    lane_offset: float,
    lane_heading_error: float,
    preview_offset: float,
    config: BehaviorControllerConfig,
) -> float:
    offset_magnitude = min(abs(lane_offset), 1.0)
    heading_magnitude = min(abs(lane_heading_error) / 0.6, 1.0)
    preview_magnitude = min(abs(preview_offset) / 0.25, 1.0)
    combined_error = max(offset_magnitude, heading_magnitude)
    curve_component = max(heading_magnitude, preview_magnitude)
    scale = (
        1.0
        - config.steering_slowdown_gain * combined_error
        - config.curve_speed_slowdown_gain * curve_component
    )
    return max(config.min_speed_scale, scale)


def clamp(value: float, limit: float) -> float:
    if value > limit:
        return limit
    if value < -limit:
        return -limit
    return value


def update_centering_bias(
    previous_bias: float,
    lane_offset: Optional[float],
    lane_heading_error: Optional[float],
    lane_available: bool,
    config: BehaviorControllerConfig,
) -> float:
    decayed_bias = previous_bias * config.centering_bias_decay
    if (
        not lane_available
        or lane_offset is None
        or lane_heading_error is None
    ):
        return clamp(decayed_bias, config.centering_bias_limit)

    if (
        abs(lane_offset) > 0.25
        or abs(lane_heading_error) > config.straight_heading_threshold
    ):
        return clamp(decayed_bias, config.centering_bias_limit)

    updated_bias = decayed_bias + lane_offset * config.centering_bias_gain
    return clamp(updated_bias, config.centering_bias_limit)


def limit_step(
    previous_value: Optional[float],
    target_value: float,
    max_delta: float,
) -> float:
    if previous_value is None or max_delta <= 0.0:
        return target_value

    lower_bound = previous_value - max_delta
    upper_bound = previous_value + max_delta
    if target_value < lower_bound:
        return lower_bound
    if target_value > upper_bound:
        return upper_bound
    return target_value


def apply_deadband(value: float, deadband: float) -> float:
    if abs(value) <= deadband:
        return 0.0
    if deadband <= 0.0:
        return value
    return (
        np_sign(value)
        * (abs(value) - deadband)
    )


def blend_preview_offset(
    filtered_offset: float,
    filtered_preview_offset: float,
    config: BehaviorControllerConfig,
    preview_gain_scale: float = 1.0,
) -> float:
    clamped_preview_gain = min(
        max(config.preview_gain * max(preview_gain_scale, 0.0), 0.0),
        1.0,
    )
    if (
        filtered_offset != 0.0
        and filtered_preview_offset != 0.0
        and filtered_offset * filtered_preview_offset < 0.0
    ):
        if config.opposing_offset_threshold <= 0.0:
            clamped_preview_gain *= config.opposing_preview_scale
        else:
            suppression_ratio = min(
                abs(filtered_offset) / config.opposing_offset_threshold,
                1.0,
            )
            clamped_preview_gain *= 1.0 - (
                (1.0 - config.opposing_preview_scale)
                * suppression_ratio
            )
    preview_gap = abs(filtered_preview_offset) - abs(filtered_offset)
    if (
        abs(filtered_offset) <= config.centered_preview_offset_threshold
        and preview_gap > 0.0
    ):
        if config.centered_preview_excess_threshold <= 0.0:
            centered_preview_scale = config.centered_preview_gain_scale
        else:
            suppression_ratio = min(
                preview_gap / config.centered_preview_excess_threshold,
                1.0,
            )
            centered_preview_scale = 1.0 - (
                (1.0 - config.centered_preview_gain_scale)
                * suppression_ratio
            )
        clamped_preview_gain *= centered_preview_scale
    return (
        filtered_offset
        + clamped_preview_gain
        * (filtered_preview_offset - filtered_offset)
    )


def attenuate_heading_error(
    filtered_offset: float,
    filtered_heading_error: float,
    config: BehaviorControllerConfig,
) -> float:
    if filtered_offset == 0.0 or filtered_heading_error == 0.0:
        return filtered_heading_error

    if filtered_offset * filtered_heading_error >= 0.0:
        return filtered_heading_error

    if config.opposing_offset_threshold <= 0.0:
        return filtered_heading_error * config.opposing_heading_scale

    suppression_ratio = min(
        abs(filtered_offset) / config.opposing_offset_threshold,
        1.0,
    )
    heading_scale = 1.0 - (
        (1.0 - config.opposing_heading_scale) * suppression_ratio
    )
    return filtered_heading_error * heading_scale


def compute_curve_outward_bias(
    filtered_offset: float,
    filtered_preview_offset: float,
    filtered_heading_error: float,
    config: BehaviorControllerConfig,
) -> float:
    curve_reference = filtered_heading_error
    if abs(curve_reference) < config.curve_outward_bias_threshold:
        curve_reference = filtered_preview_offset
    if abs(curve_reference) < config.curve_outward_bias_threshold:
        return 0.0

    if filtered_offset == 0.0 or filtered_offset * curve_reference >= 0.0:
        return 0.0

    curve_strength = max(
        abs(filtered_heading_error) / 0.35,
        abs(filtered_preview_offset) / 0.18,
    )
    outward_bias = min(
        config.curve_outward_bias_gain * curve_strength,
        config.curve_outward_bias_limit,
    )
    return -np_sign(curve_reference) * outward_bias


def should_settle_center_tracking(
    lane_state: str,
    filtered_offset: float,
    filtered_heading_error: float,
    filtered_preview_offset: float,
    config: BehaviorControllerConfig,
) -> bool:
    if lane_state != DOUBLE_LANE_STATE:
        return False

    return (
        abs(filtered_offset) <= config.center_settle_offset_threshold
        and abs(filtered_heading_error)
        <= config.center_settle_heading_threshold
        and abs(filtered_preview_offset)
        <= config.center_settle_preview_threshold
    )


def np_sign(value: float) -> float:
    if value > 0.0:
        return 1.0
    if value < 0.0:
        return -1.0
    return 0.0
