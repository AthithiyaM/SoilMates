"""Ideal planar differential-drive kinematics for SoilMates (SI units)."""

from dataclasses import dataclass
from math import cos, isfinite, pi, remainder, sin, tau


def _require_finite(**values: float) -> None:
    for name, value in values.items():
        if not isfinite(value):
            raise ValueError(f"{name} must be finite")


def _require_positive(value: float, name: str) -> None:
    if not isfinite(value) or value <= 0.0:
        raise ValueError(f"{name} must be finite and positive")


@dataclass(frozen=True)
class Pose:
    """World pose at the wheel-centre midpoint, projected onto the ground.

    Positive heading turns left from world +x. Heading is stored in [-pi, pi).
    """

    x_m: float
    y_m: float
    theta_rad: float

    def __post_init__(self) -> None:
        _require_finite(x_m=self.x_m, y_m=self.y_m, theta_rad=self.theta_rad)
        heading = remainder(self.theta_rad, tau)
        object.__setattr__(self, "theta_rad", -pi if heading == pi else heading)


def twist_from_side_speeds(
    left_velocity_mps: float, right_velocity_mps: float, *, effective_track_m: float
) -> tuple[float, float]:
    """Return (forward speed in m/s, yaw rate in rad/s)."""
    _require_positive(effective_track_m, "effective_track_m")
    _require_finite(left_velocity_mps=left_velocity_mps, right_velocity_mps=right_velocity_mps)
    forward_velocity_mps = 0.5 * left_velocity_mps + 0.5 * right_velocity_mps
    yaw_rate_radps = (right_velocity_mps - left_velocity_mps) / effective_track_m
    _require_finite(yaw_rate_radps=yaw_rate_radps)
    return forward_velocity_mps, yaw_rate_radps


def side_speeds_from_twist(
    forward_velocity_mps: float, yaw_rate_radps: float, *, effective_track_m: float
) -> tuple[float, float]:
    """Return (left, right) in m/s, positive forward on either side."""
    _require_positive(effective_track_m, "effective_track_m")
    _require_finite(forward_velocity_mps=forward_velocity_mps, yaw_rate_radps=yaw_rate_radps)
    turn_velocity_mps = (0.5 * effective_track_m) * yaw_rate_radps
    left_velocity_mps = forward_velocity_mps - turn_velocity_mps
    right_velocity_mps = forward_velocity_mps + turn_velocity_mps
    _require_finite(left_velocity_mps=left_velocity_mps, right_velocity_mps=right_velocity_mps)
    return left_velocity_mps, right_velocity_mps


def wheel_linear_speed(wheel_angular_speed_radps: float, *, wheel_radius_m: float) -> float:
    """Convert signed wheel-shaft angular speed to ideal rolling speed (m/s)."""
    _require_positive(wheel_radius_m, "wheel_radius_m")
    _require_finite(wheel_angular_speed_radps=wheel_angular_speed_radps)
    wheel_velocity_mps = wheel_radius_m * wheel_angular_speed_radps
    _require_finite(wheel_velocity_mps=wheel_velocity_mps)
    return wheel_velocity_mps


def step_pose(
    pose: Pose,
    left_velocity_mps: float,
    right_velocity_mps: float,
    *,
    effective_track_m: float,
    dt_s: float,
) -> Pose:
    """Advance one tick, holding both side speeds constant over dt_s."""
    _require_positive(dt_s, "dt_s")
    forward_velocity_mps, yaw_rate_radps = twist_from_side_speeds(
        left_velocity_mps, right_velocity_mps, effective_track_m=effective_track_m
    )
    heading_change_rad = yaw_rate_radps * dt_s
    _require_finite(heading_change_rad=heading_change_rad)
    half_turn_rad = 0.5 * heading_change_rad
    # The chord is the arc length scaled by sinc(half the turn angle).
    sinc = sin(half_turn_rad) / half_turn_rad if half_turn_rad != 0.0 else 1.0
    chord_m = forward_velocity_mps * dt_s * sinc
    mid_heading_rad = pose.theta_rad + half_turn_rad
    return Pose(
        x_m=pose.x_m + chord_m * cos(mid_heading_rad),
        y_m=pose.y_m + chord_m * sin(mid_heading_rad),
        theta_rad=pose.theta_rad + heading_change_rad,
    )
