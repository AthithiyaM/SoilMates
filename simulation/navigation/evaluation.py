"""Sampled tracking metrics for a completed row simulation trace."""

from collections.abc import Sequence
from dataclasses import dataclass
from math import fsum, isclose, isfinite, radians, sqrt

from .row_simulation import SimulationSample


@dataclass(frozen=True)
class SettlingBands:
    lateral_m: float = 0.030
    heading_rad: float = radians(5)
    min_hold_s: float = 2.0

    def __post_init__(self) -> None:
        for value in (self.lateral_m, self.heading_rad, self.min_hold_s):
            if not isfinite(value) or value <= 0.0:
                raise ValueError("settling tolerances and hold time must be finite and positive")


@dataclass(frozen=True)
class TrackingMetrics:
    settling_time_s: float | None
    max_abs_lateral_m: float
    lateral_overshoot_m: float | None
    rms_lateral_m: float
    final_lateral_m: float
    final_heading_rad: float
    max_abs_yaw_rate_radps: float
    max_abs_side_speed_mps: float
    max_abs_applied_side_speed_mps: float
    saturated_ticks: int
    saturated_tick_percent: float
    saturated_duration_s: float


def measure_tracking(
    trace: Sequence[SimulationSample], bands: SettlingBands = SettlingBands()
) -> TrackingMetrics:
    """Measure relative to the first timestamp; None means unavailable/not settled."""
    if len(trace) < 2 or trace[-1].command is not None:
        raise ValueError("expected a completed trace with at least one interval")
    times = [sample.sim_time_s for sample in trace]
    lateral = [sample.observation.lateral_error_m for sample in trace]
    heading = [sample.observation.heading_error_rad for sample in trace]
    if not all(isfinite(value) for series in (times, lateral, heading) for value in series):
        raise ValueError("timestamps and tracking errors must be finite")

    last_outside = -1
    for i, (ey, etheta) in enumerate(zip(lateral, heading, strict=True)):
        if abs(ey) > bands.lateral_m or abs(etheta) > bands.heading_rad:
            last_outside = i
    entry = last_outside + 1
    settling = None
    if entry < len(trace):
        hold_s = times[-1] - times[entry]
        if hold_s >= bands.min_hold_s or isclose(hold_s, bands.min_hold_s, abs_tol=1e-12, rel_tol=0):
            settling = times[entry] - times[0]

    peak_yaw = peak_speed = peak_applied_speed = 0.0
    saturated_intervals = []
    areas = []
    for i, sample in enumerate(trace[:-1]):
        dt_s = times[i + 1] - times[i]
        command = sample.command
        applied = sample.applied_command
        if dt_s <= 0.0 or command is None or applied is None:
            raise ValueError("each interval needs increasing timestamps and an outgoing command")
        areas.append(dt_s * (lateral[i] ** 2 + lateral[i + 1] ** 2) / 2)
        peak_yaw = max(peak_yaw, abs(command.yaw_rate_radps))
        peak_speed = max(peak_speed, abs(command.left_velocity_mps), abs(command.right_velocity_mps))
        peak_applied_speed = max(peak_applied_speed, abs(applied.left_velocity_mps), abs(applied.right_velocity_mps))
        if sample.saturated:
            saturated_intervals.append(dt_s)

    overshoot = None
    if lateral[0] > 0.0:
        overshoot = max(0.0, -min(lateral))
    elif lateral[0] < 0.0:
        overshoot = max(0.0, max(lateral))
    return TrackingMetrics(
        settling, max(map(abs, lateral)), overshoot,
        sqrt(fsum(areas) / (times[-1] - times[0])),
        lateral[-1], heading[-1], peak_yaw, peak_speed,
        peak_applied_speed, len(saturated_intervals),
        100 * len(saturated_intervals) / (len(trace) - 1), fsum(saturated_intervals),
    )
