"""Straight crop-row geometry and ideal simulated row observations."""

from dataclasses import dataclass
from math import cos, isfinite, pi, remainder, sin, tau

from .kinematics import Pose


@dataclass(frozen=True)
class StraightRow:
    """An infinite centreline defined by a point and a travel direction."""

    x_m: float
    y_m: float
    heading_rad: float

    def __post_init__(self) -> None:
        for name in ("x_m", "y_m", "heading_rad"):
            if not isfinite(getattr(self, name)):
                raise ValueError(f"{name} must be finite")
        heading = remainder(self.heading_rad, tau)
        object.__setattr__(self, "heading_rad", -pi if heading == pi else heading)


@dataclass(frozen=True)
class RowObservation:
    """Signed errors: positive lateral is row-left; positive heading is CCW."""

    lateral_error_m: float
    heading_error_rad: float


def observe_row(row: StraightRow, pose: Pose) -> RowObservation:
    """Compute the exact row-relative observation from a ground-truth pose."""
    dx_m = pose.x_m - row.x_m
    dy_m = pose.y_m - row.y_m
    # Project the displacement onto the row's left normal.
    lateral_error_m = -sin(row.heading_rad) * dx_m + cos(row.heading_rad) * dy_m
    heading_error_rad = remainder(pose.theta_rad - row.heading_rad, tau)
    return RowObservation(lateral_error_m, -pi if heading_error_rad == pi else heading_error_rad)
