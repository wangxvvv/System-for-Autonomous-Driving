from smart_car_hardware.chassis_kinematics import (
    build_differential_drive_command,
    build_stale_command,
)


def test_build_differential_drive_command_for_straight_motion():
    command = build_differential_drive_command(
        linear_velocity_mps=0.28,
        angular_velocity_radps=0.0,
        track_width_m=0.34,
        wheel_radius_m=0.07,
        max_linear_speed_mps=0.6,
        max_angular_speed_radps=2.5,
        max_wheel_angular_speed_radps=12.0,
    )

    assert command.command_stale is False
    assert command.left_wheel_angular_velocity_radps == 4.0
    assert command.right_wheel_angular_velocity_radps == 4.0


def test_build_differential_drive_command_for_turning_motion():
    command = build_differential_drive_command(
        linear_velocity_mps=0.2,
        angular_velocity_radps=1.0,
        track_width_m=0.34,
        wheel_radius_m=0.1,
        max_linear_speed_mps=0.6,
        max_angular_speed_radps=2.5,
        max_wheel_angular_speed_radps=12.0,
    )

    assert round(command.left_wheel_angular_velocity_radps, 2) == 0.30
    assert round(command.right_wheel_angular_velocity_radps, 2) == 3.70


def test_build_differential_drive_command_clamps_wheel_speed():
    command = build_differential_drive_command(
        linear_velocity_mps=1.0,
        angular_velocity_radps=0.0,
        track_width_m=0.34,
        wheel_radius_m=0.05,
        max_linear_speed_mps=0.6,
        max_angular_speed_radps=2.5,
        max_wheel_angular_speed_radps=8.0,
    )

    assert command.linear_velocity_mps == 0.6
    assert command.left_wheel_angular_velocity_radps == 8.0
    assert command.right_wheel_angular_velocity_radps == 8.0


def test_build_stale_command_zeroes_outputs():
    command = build_stale_command()

    assert command.command_stale is True
    assert command.linear_velocity_mps == 0.0
    assert command.angular_velocity_radps == 0.0
    assert command.left_wheel_angular_velocity_radps == 0.0
    assert command.right_wheel_angular_velocity_radps == 0.0
