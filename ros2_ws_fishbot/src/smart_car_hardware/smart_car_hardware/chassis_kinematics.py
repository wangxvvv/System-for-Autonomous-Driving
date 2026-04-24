from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class DifferentialDriveCommandData:
    linear_velocity_mps: float
    angular_velocity_radps: float
    left_wheel_angular_velocity_radps: float
    right_wheel_angular_velocity_radps: float
    command_stale: bool = False


def clamp_symmetric(value: float, limit: float) -> float:
    if limit <= 0.0:
        return 0.0
    if value > limit:
        return limit
    if value < -limit:
        return -limit
    return value


def build_differential_drive_command(
    linear_velocity_mps: float,
    angular_velocity_radps: float,
    track_width_m: float,
    wheel_radius_m: float,
    max_linear_speed_mps: float,
    max_angular_speed_radps: float,
    max_wheel_angular_speed_radps: float,
) -> DifferentialDriveCommandData:
    safe_track_width_m = max(track_width_m, 0.0)
    safe_wheel_radius_m = max(wheel_radius_m, 1e-6)
    limited_linear_velocity = clamp_symmetric(
        linear_velocity_mps,
        max_linear_speed_mps,
    )
    limited_angular_velocity = clamp_symmetric(
        angular_velocity_radps,
        max_angular_speed_radps,
    )

    left_linear_velocity = (
        limited_linear_velocity
        - limited_angular_velocity * safe_track_width_m / 2.0
    )
    right_linear_velocity = (
        limited_linear_velocity
        + limited_angular_velocity * safe_track_width_m / 2.0
    )

    left_wheel_angular_velocity = clamp_symmetric(
        left_linear_velocity / safe_wheel_radius_m,
        max_wheel_angular_speed_radps,
    )
    right_wheel_angular_velocity = clamp_symmetric(
        right_linear_velocity / safe_wheel_radius_m,
        max_wheel_angular_speed_radps,
    )
    return DifferentialDriveCommandData(
        linear_velocity_mps=limited_linear_velocity,
        angular_velocity_radps=limited_angular_velocity,
        left_wheel_angular_velocity_radps=left_wheel_angular_velocity,
        right_wheel_angular_velocity_radps=right_wheel_angular_velocity,
        command_stale=False,
    )


def build_stale_command() -> DifferentialDriveCommandData:
    return DifferentialDriveCommandData(
        linear_velocity_mps=0.0,
        angular_velocity_radps=0.0,
        left_wheel_angular_velocity_radps=0.0,
        right_wheel_angular_velocity_radps=0.0,
        command_stale=True,
    )
