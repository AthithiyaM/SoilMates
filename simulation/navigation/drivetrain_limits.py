"""Symmetric side-speed saturation for a differential drivetrain."""

from dataclasses import dataclass
from math import copysign, isfinite
from sys import float_info


@dataclass(frozen=True)
class LimitedSideSpeeds:
    left_velocity_mps: float
    right_velocity_mps: float
    scale: float
    saturated: bool


def limit_side_speeds(
    left_velocity_mps: float, right_velocity_mps: float, *, max_side_speed_mps: float
) -> LimitedSideSpeeds:
    """Apply a common scale to signed side speeds if either exceeds the cap."""
    if not isfinite(max_side_speed_mps) or max_side_speed_mps <= 0.0:
        raise ValueError("max_side_speed_mps must be finite and positive")
    if not isfinite(left_velocity_mps) or not isfinite(right_velocity_mps):
        raise ValueError("requested side speeds must be finite")

    peak = max(abs(left_velocity_mps), abs(right_velocity_mps))
    if peak <= max_side_speed_mps:
        return LimitedSideSpeeds(left_velocity_mps, right_velocity_mps, 1.0, False)

    scale = max_side_speed_mps / peak

    def scaled(speed: float) -> float:
        # Pin the peak to the cap to avoid exceeding it through roundoff.
        if abs(speed) == peak:
            return copysign(max_side_speed_mps, speed)
        if scale < float_info.min:
            return (speed / peak) * max_side_speed_mps
        return speed * scale

    return LimitedSideSpeeds(scaled(left_velocity_mps), scaled(right_velocity_mps), scale, True)
