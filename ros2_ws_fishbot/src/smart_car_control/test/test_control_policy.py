from smart_car_control.control_policy import (
    BehaviorControllerConfig,
    ControlCommand,
    EnvironmentOverrideState,
    SLOW_OBJECT_LABEL,
    STOP_OBJECT_LABEL,
    apply_environment_override,
    build_control_command,
    expire_environment_override_state,
    limit_step,
    select_lane_search_direction,
    should_activate_lane_search,
    update_environment_override_state,
    update_centering_bias,
)


def test_controller_stops_when_lane_is_missing():
    command = build_control_command(
        lane_offset=None,
        lane_heading_error=None,
        lane_preview_offset=None,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=None,
        config=BehaviorControllerConfig(),
    )

    assert command.linear_speed == 0.0
    assert command.angular_speed == 0.0
    assert command.lane_available is False
    assert command.search_active is True


def test_controller_stops_when_lane_signal_is_stale():
    command = build_control_command(
        lane_offset=0.1,
        lane_heading_error=0.0,
        lane_preview_offset=0.1,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=2.0,
        config=BehaviorControllerConfig(
            lane_timeout_sec=0.5,
            lane_search_timeout_sec=1.2,
        ),
    )

    assert command.linear_speed == 0.0
    assert command.angular_speed == 0.0
    assert command.search_active is False


def test_controller_uses_base_speed_on_clear_road():
    command = build_control_command(
        lane_offset=0.0,
        lane_heading_error=0.0,
        lane_preview_offset=0.0,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(),
    )

    assert command.linear_speed == 0.2
    assert command.angular_speed == 0.0
    assert command.lane_state == 'double'


def test_controller_slows_down_in_cautious_environment():
    command = build_control_command(
        lane_offset=0.0,
        lane_heading_error=0.0,
        lane_preview_offset=0.0,
        lane_bias_correction=0.0,
        environment_label='curve',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(base_speed=0.2, slow_speed=0.08),
    )

    assert command.linear_speed == 0.08


def test_controller_reduces_speed_in_single_lane_mode():
    command = build_control_command(
        lane_offset=0.04,
        lane_heading_error=0.02,
        lane_preview_offset=0.06,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            base_speed=0.2,
            single_lane_speed=0.08,
        ),
        lane_state='left_only',
    )

    assert command.linear_speed <= 0.08
    assert command.lane_state == 'left_only'


def test_single_lane_ignores_heading_and_preview_noise_when_centered():
    command = build_control_command(
        lane_offset=0.0,
        lane_heading_error=0.30,
        lane_preview_offset=0.35,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            base_speed=0.2,
            single_lane_speed=0.08,
            steering_gain=1.0,
            heading_gain=1.0,
            preview_gain=1.0,
            derivative_gain=0.0,
            offset_deadband=0.0,
            heading_deadband=0.0,
            preview_deadband=0.0,
        ),
        lane_state='left_only',
    )

    assert command.linear_speed > 0.0
    assert command.angular_speed == 0.0
    assert command.lane_state == 'left_only'


def test_single_lane_large_offset_falls_back_to_search():
    command = build_control_command(
        lane_offset=-0.82,
        lane_heading_error=0.0,
        lane_preview_offset=-0.82,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            base_speed=0.2,
            single_lane_speed=0.08,
            single_lane_max_abs_offset=0.35,
        ),
        lane_state='right_only',
    )

    assert command.linear_speed == 0.0
    assert command.angular_speed == 0.0
    assert command.lane_available is False
    assert command.search_active is True
    assert command.lane_state == 'right_only'


def test_unconfirmed_lane_candidate_moves_cautiously():
    command = build_control_command(
        lane_offset=0.03,
        lane_heading_error=0.02,
        lane_preview_offset=0.05,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            base_speed=0.2,
            single_lane_speed=0.07,
        ),
        lane_state='double',
        lane_confirmed=False,
    )

    assert command.linear_speed <= 0.07
    assert command.linear_speed > 0.0
    assert command.lane_available is True


def test_camera_offset_biases_centerline_error_without_cli_override():
    baseline_command = build_control_command(
        lane_offset=0.0,
        lane_heading_error=0.0,
        lane_preview_offset=0.0,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=1.0,
            heading_gain=0.0,
            preview_gain=0.0,
            offset_deadband=0.0,
        ),
    )
    offset_command = build_control_command(
        lane_offset=0.0,
        lane_heading_error=0.0,
        lane_preview_offset=0.0,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=1.0,
            heading_gain=0.0,
            preview_gain=0.0,
            offset_deadband=0.0,
            camera_offset=0.08,
        ),
        lane_state='double',
    )

    assert baseline_command.angular_speed == 0.0
    assert offset_command.angular_speed < 0.0


def test_derivative_gain_softens_steering_when_error_is_falling():
    baseline_command = build_control_command(
        lane_offset=0.10,
        lane_heading_error=0.0,
        lane_preview_offset=0.10,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=1.0,
            heading_gain=0.0,
            preview_gain=0.0,
            derivative_gain=0.0,
            offset_deadband=0.0,
        ),
        lane_state='double',
        previous_tracking_error=0.20,
    )
    derivative_command = build_control_command(
        lane_offset=0.10,
        lane_heading_error=0.0,
        lane_preview_offset=0.10,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=1.0,
            heading_gain=0.0,
            preview_gain=0.0,
            derivative_gain=0.5,
            offset_deadband=0.0,
        ),
        lane_state='double',
        previous_tracking_error=0.20,
    )

    assert abs(derivative_command.angular_speed) < abs(
        baseline_command.angular_speed
    )


def test_controller_reduces_speed_and_clamps_turn_rate():
    command = build_control_command(
        lane_offset=1.0,
        lane_heading_error=0.0,
        lane_preview_offset=1.0,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            base_speed=0.3,
            steering_gain=2.0,
            preview_gain=0.0,
            max_angular_speed=1.2,
            steering_slowdown_gain=0.8,
            min_speed_scale=0.4,
        ),
    )

    assert command.linear_speed == 0.12
    assert command.angular_speed == -1.2
    assert command.lane_available is True


def test_controller_creeps_forward_when_lane_is_recently_missing():
    command = build_control_command(
        lane_offset=None,
        lane_heading_error=None,
        lane_preview_offset=None,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.8,
        config=BehaviorControllerConfig(
            lane_search_timeout_sec=1.2,
            lane_reacquire_timeout_sec=1.2,
            lane_reacquire_speed=0.05,
        ),
        previous_tracking_error=0.04,
    )

    assert command.linear_speed == 0.05
    assert command.angular_speed == 0.0
    assert command.lane_available is False
    assert command.search_active is True


def test_controller_stops_reacquire_motion_after_timeout():
    command = build_control_command(
        lane_offset=None,
        lane_heading_error=None,
        lane_preview_offset=None,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=1.6,
        config=BehaviorControllerConfig(
            lane_search_timeout_sec=2.0,
            lane_reacquire_timeout_sec=1.2,
            lane_reacquire_speed=0.05,
        ),
        previous_tracking_error=0.04,
    )

    assert command.linear_speed == 0.0
    assert command.angular_speed == 0.0
    assert command.lane_available is False
    assert command.search_active is True


def test_controller_does_not_creep_without_recent_centered_tracking():
    command = build_control_command(
        lane_offset=None,
        lane_heading_error=None,
        lane_preview_offset=None,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.6,
        config=BehaviorControllerConfig(
            lane_search_timeout_sec=1.2,
            lane_reacquire_timeout_sec=1.2,
            lane_reacquire_speed=0.05,
            lane_reacquire_max_abs_tracking_error=0.10,
        ),
        previous_tracking_error=0.22,
    )

    assert command.linear_speed == 0.0
    assert command.angular_speed == 0.0
    assert command.lane_available is False
    assert command.search_active is True


def test_lane_search_can_be_disabled_explicitly():
    assert not should_activate_lane_search(
        lane_age_sec=0.2,
        config=BehaviorControllerConfig(lane_search_enabled=False),
    )


def test_lane_search_direction_prefers_preview_then_offset_then_heading():
    assert (
        select_lane_search_direction(
            lane_offset=0.10,
            lane_preview_offset=0.18,
            lane_heading_error=-0.12,
            fallback_direction=-1.0,
        )
        == -1.0
    )
    assert (
        select_lane_search_direction(
            lane_offset=-0.08,
            lane_preview_offset=None,
            lane_heading_error=0.12,
            fallback_direction=1.0,
        )
        == 1.0
    )
    assert (
        select_lane_search_direction(
            lane_offset=None,
            lane_preview_offset=None,
            lane_heading_error=-0.20,
            fallback_direction=1.0,
        )
        == 1.0
    )


def test_controller_uses_heading_error_to_turn_before_large_offset():
    command = build_control_command(
        lane_offset=0.02,
        lane_heading_error=0.25,
        lane_preview_offset=0.12,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=0.8,
            heading_gain=1.4,
            preview_gain=0.6,
            max_angular_speed=1.5,
        ),
    )

    assert command.angular_speed < -0.3


def test_controller_slows_down_for_large_heading_error():
    command = build_control_command(
        lane_offset=0.0,
        lane_heading_error=0.6,
        lane_preview_offset=0.0,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            base_speed=0.3,
            steering_slowdown_gain=0.8,
            min_speed_scale=0.4,
        ),
    )

    assert command.linear_speed == 0.12


def test_controller_ignores_small_offset_and_heading_noise():
    command = build_control_command(
        lane_offset=0.02,
        lane_heading_error=0.03,
        lane_preview_offset=0.02,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            offset_deadband=0.025,
            heading_deadband=0.035,
        ),
    )

    assert command.angular_speed == 0.0


def test_controller_settles_double_lane_when_all_errors_are_small():
    command = build_control_command(
        lane_offset=0.018,
        lane_heading_error=0.040,
        lane_preview_offset=0.055,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=1.0,
            heading_gain=1.0,
            preview_gain=1.0,
            derivative_gain=0.0,
            offset_deadband=0.0,
            heading_deadband=0.0,
            preview_deadband=0.0,
            center_settle_offset_threshold=0.03,
            center_settle_heading_threshold=0.05,
            center_settle_preview_threshold=0.06,
        ),
        lane_state='double',
    )

    assert command.angular_speed == 0.0


def test_controller_does_not_settle_double_lane_when_preview_is_large():
    command = build_control_command(
        lane_offset=0.018,
        lane_heading_error=0.040,
        lane_preview_offset=0.16,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=1.0,
            heading_gain=1.0,
            preview_gain=1.0,
            derivative_gain=0.0,
            offset_deadband=0.0,
            heading_deadband=0.0,
            preview_deadband=0.0,
            center_settle_offset_threshold=0.03,
            center_settle_heading_threshold=0.05,
            center_settle_preview_threshold=0.06,
        ),
        lane_state='double',
    )

    assert command.angular_speed < 0.0


def test_centering_bias_accumulates_only_on_small_straight_errors():
    config = BehaviorControllerConfig(
        centering_bias_gain=0.04,
        centering_bias_decay=0.92,
        centering_bias_limit=0.04,
        straight_heading_threshold=0.18,
    )

    updated_bias = update_centering_bias(
        previous_bias=0.0,
        lane_offset=0.05,
        lane_heading_error=0.04,
        lane_available=True,
        config=config,
    )
    suppressed_bias = update_centering_bias(
        previous_bias=updated_bias,
        lane_offset=0.18,
        lane_heading_error=0.30,
        lane_available=True,
        config=config,
    )

    assert updated_bias > 0.0
    assert suppressed_bias < updated_bias


def test_limit_step_caps_angular_command_change():
    limited = limit_step(
        previous_value=0.10,
        target_value=0.45,
        max_delta=0.12,
    )

    assert limited == 0.22


def test_controller_reduces_heading_pull_when_offset_opposes_curve():
    command = build_control_command(
        lane_offset=-0.09,
        lane_heading_error=0.20,
        lane_preview_offset=0.12,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=0.8,
            heading_gain=0.9,
            opposing_heading_scale=0.2,
            opposing_offset_threshold=0.05,
        ),
    )

    assert command.angular_speed > 0.02


def test_controller_keeps_heading_pull_when_offset_matches_curve():
    command = build_control_command(
        lane_offset=0.05,
        lane_heading_error=0.20,
        lane_preview_offset=0.16,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=0.8,
            heading_gain=0.9,
            opposing_heading_scale=0.2,
            opposing_offset_threshold=0.05,
        ),
    )

    assert command.angular_speed < -0.18


def test_controller_uses_preview_offset_to_start_turning_smoothly():
    command = build_control_command(
        lane_offset=0.0,
        lane_heading_error=0.0,
        lane_preview_offset=0.18,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=0.8,
            heading_gain=0.0,
            preview_gain=0.6,
        ),
    )

    assert command.angular_speed < -0.03


def test_preview_offset_prioritizes_return_to_center_when_inside_curve():
    baseline_command = build_control_command(
        lane_offset=-0.10,
        lane_heading_error=0.0,
        lane_preview_offset=-0.10,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=0.8,
            heading_gain=0.0,
            preview_gain=0.6,
        ),
    )
    command = build_control_command(
        lane_offset=-0.10,
        lane_heading_error=0.0,
        lane_preview_offset=0.12,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=0.8,
            heading_gain=0.0,
            preview_gain=0.6,
        ),
    )

    assert command.angular_speed > baseline_command.angular_speed


def test_controller_adds_outward_bias_when_cutting_inside_curve():
    command = build_control_command(
        lane_offset=-0.06,
        lane_heading_error=0.18,
        lane_preview_offset=0.16,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=0.8,
            heading_gain=0.55,
            preview_gain=0.55,
            curve_outward_bias_gain=0.05,
            curve_outward_bias_limit=0.05,
            curve_outward_bias_threshold=0.08,
        ),
    )

    assert command.angular_speed > -0.02


def test_controller_limits_preview_pull_when_near_center_is_stable():
    baseline_command = build_control_command(
        lane_offset=0.01,
        lane_heading_error=0.0,
        lane_preview_offset=0.18,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=0.8,
            heading_gain=0.0,
            preview_gain=0.6,
            centered_preview_gain_scale=1.0,
        ),
    )
    command = build_control_command(
        lane_offset=0.01,
        lane_heading_error=0.0,
        lane_preview_offset=0.18,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(
            steering_gain=0.8,
            heading_gain=0.0,
            preview_gain=0.6,
            centered_preview_offset_threshold=0.05,
            centered_preview_excess_threshold=0.08,
            centered_preview_gain_scale=0.4,
        ),
    )

    assert command.angular_speed < 0.0
    assert abs(command.angular_speed) < abs(baseline_command.angular_speed)


def test_controller_slows_more_when_preview_indicates_strong_curve():
    straight_command = build_control_command(
        lane_offset=0.0,
        lane_heading_error=0.0,
        lane_preview_offset=0.0,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(base_speed=0.2),
    )
    curve_command = build_control_command(
        lane_offset=0.02,
        lane_heading_error=0.12,
        lane_preview_offset=0.18,
        lane_bias_correction=0.0,
        environment_label='road',
        lane_age_sec=0.1,
        config=BehaviorControllerConfig(base_speed=0.2),
    )

    assert curve_command.linear_speed < straight_command.linear_speed


def test_stop_override_stops_vehicle_immediately():
    command = apply_environment_override(
        ControlCommand(
            linear_speed=0.18,
            angular_speed=-0.2,
            lane_available=True,
        ),
        STOP_OBJECT_LABEL,
        BehaviorControllerConfig(),
    )

    assert command.linear_speed == 0.0
    assert command.angular_speed == 0.0
    assert command.lane_available is False


def test_slow_override_limits_linear_speed_only():
    command = apply_environment_override(
        ControlCommand(
            linear_speed=0.18,
            angular_speed=-0.2,
            lane_available=True,
        ),
        SLOW_OBJECT_LABEL,
        BehaviorControllerConfig(slow_speed=0.08),
    )

    assert command.linear_speed == 0.08
    assert command.angular_speed == -0.2
    assert command.lane_available is True


def test_environment_override_does_not_retrigger_without_label_reset():
    state = update_environment_override_state(
        previous_state=EnvironmentOverrideState(),
        environment_label=STOP_OBJECT_LABEL,
        now_sec=5.0,
        stop_duration_sec=3.0,
        slow_duration_sec=3.0,
    )
    repeated_state = update_environment_override_state(
        previous_state=state,
        environment_label=STOP_OBJECT_LABEL,
        now_sec=6.0,
        stop_duration_sec=3.0,
        slow_duration_sec=3.0,
    )
    expired_state = expire_environment_override_state(repeated_state, 8.1)
    after_expiry_state = update_environment_override_state(
        previous_state=expired_state,
        environment_label=STOP_OBJECT_LABEL,
        now_sec=8.2,
        stop_duration_sec=3.0,
        slow_duration_sec=3.0,
    )

    assert repeated_state.expires_at_sec == state.expires_at_sec
    assert expired_state.active_label is None
    assert after_expiry_state.active_label is None


def test_stop_override_can_hold_for_ten_seconds():
    active_state = update_environment_override_state(
        previous_state=EnvironmentOverrideState(),
        environment_label=STOP_OBJECT_LABEL,
        now_sec=5.0,
        stop_duration_sec=10.0,
        slow_duration_sec=3.0,
    )
    still_active_state = expire_environment_override_state(active_state, 14.9)
    expired_state = expire_environment_override_state(active_state, 15.1)

    assert active_state.expires_at_sec == 15.0
    assert still_active_state.active_label == STOP_OBJECT_LABEL
    assert expired_state.active_label is None


def test_environment_override_rearms_after_returning_to_road():
    active_state = update_environment_override_state(
        previous_state=EnvironmentOverrideState(),
        environment_label=STOP_OBJECT_LABEL,
        now_sec=5.0,
        stop_duration_sec=3.0,
        slow_duration_sec=3.0,
    )
    road_state = update_environment_override_state(
        previous_state=active_state,
        environment_label='road',
        now_sec=5.1,
        stop_duration_sec=3.0,
        slow_duration_sec=3.0,
    )
    cleared_state = expire_environment_override_state(road_state, 8.1)
    retriggered_state = update_environment_override_state(
        previous_state=cleared_state,
        environment_label=STOP_OBJECT_LABEL,
        now_sec=8.2,
        stop_duration_sec=3.0,
        slow_duration_sec=3.0,
    )

    assert cleared_state.active_label is None
    assert retriggered_state.active_label == STOP_OBJECT_LABEL
    assert retriggered_state.expires_at_sec == 11.2


def test_stop_override_has_priority_over_active_slow_override():
    slow_state = update_environment_override_state(
        previous_state=EnvironmentOverrideState(),
        environment_label=SLOW_OBJECT_LABEL,
        now_sec=2.0,
        stop_duration_sec=3.0,
        slow_duration_sec=3.0,
    )
    stop_state = update_environment_override_state(
        previous_state=slow_state,
        environment_label=STOP_OBJECT_LABEL,
        now_sec=2.5,
        stop_duration_sec=3.0,
        slow_duration_sec=3.0,
    )

    assert slow_state.active_label == SLOW_OBJECT_LABEL
    assert stop_state.active_label == STOP_OBJECT_LABEL
    assert stop_state.expires_at_sec == 5.5
