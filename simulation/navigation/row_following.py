"""Stateless proportional steering for forward straight-row tracking."""

from dataclasses import dataclass
from math import isfinite, pi

from .kinematics import side_speeds_from_twist
from .row_geometry import RowObservation


@dataclass(frozen=True)
class DriveCommand:
    """Requested body and drivetrain velocities in SI units, before limits."""

    forward_velocity_mps: float
    yaw_rate_radps: float
    left_velocity_mps: float
    right_velocity_mps: float


def proportional_command(
    observation: RowObservation,
    *,
    ky: float,
    ktheta: float,
    forward_velocity_mps: float,
    effective_track_m: float,
) -> DriveCommand:
    """Steer from signed row errors using ky in rad/(m s) and ktheta in 1/s.

    Zero forward speed stops both sides. Reverse travel is unsupported, and
    the returned requests are not saturated.
    """
    for name, value in (
        ("ky", ky), ("ktheta", ktheta), ("forward_velocity_mps", forward_velocity_mps)
    ):
        if not isfinite(value) or value < 0.0:
            raise ValueError(f"{name} must be finite and nonnegative")
    if not isfinite(observation.lateral_error_m):
        raise ValueError("lateral_error_m must be finite")
    if not -pi <= observation.heading_error_rad < pi:
        raise ValueError("heading_error_rad must be finite and in [-pi, pi)")

    yaw_rate_radps = 0.0
    if forward_velocity_mps > 0.0:
        yaw_rate_radps = -ky * observation.lateral_error_m - ktheta * observation.heading_error_rad

    left_mps, right_mps = side_speeds_from_twist(
        forward_velocity_mps, yaw_rate_radps, effective_track_m=effective_track_m
    )
    return DriveCommand(forward_velocity_mps, yaw_rate_radps, left_mps, right_mps)
