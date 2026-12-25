from dataclasses import replace
from math import sqrt

import pytest

from simulation.navigation.evaluation import SettlingBands, measure_tracking
from simulation.navigation.kinematics import Pose
from simulation.navigation.row_following import DriveCommand
from simulation.navigation.row_geometry import RowObservation
from simulation.navigation.row_simulation import SimulationSample


def make_trace(rows):
    return tuple(
        SimulationSample(
            i, time, Pose(0.0, lateral, heading), RowObservation(lateral, heading),
            DriveCommand(0.1, -2.0, 0.7, -0.5) if i < len(rows) - 1 else None,
        )
        for i, (time, lateral, heading) in enumerate(rows)
    )


def test_time_weighted_metrics_and_terminal_state():
    trace = make_trace([(0, 0.1, 0), (1, 0, 0), (3, -0.05, -0.2)])
    result = measure_tracking(trace)
    assert result.rms_lateral_m == pytest.approx(sqrt(0.0075 / 3))
    assert result.max_abs_lateral_m == 0.1
    assert result.lateral_overshoot_m == 0.05
    assert result.final_lateral_m == -0.05
    assert result.final_heading_rad == -0.2
    assert result.max_abs_yaw_rate_radps == 2.0
    assert result.max_abs_side_speed_mps == 0.7


def test_settling_requires_both_errors_and_uses_last_reentry():
    bands = SettlingBands()
    trace = make_trace([(0, 0.1, 0), (1, 0, 0), (2, 0, 0.2),
                        (3, bands.lateral_m, -bands.heading_rad), (5, 0, 0)])
    assert measure_tracking(trace, bands).settling_time_s == 3.0


@pytest.mark.parametrize("rows", [
    [(0, 0.1, 0), (3, 0.1, 0)],
    [(0, 0.1, 0), (2, 0, 0), (3, 0, 0)],
    [(0, 0, 0), (2, 0, 0), (3, 0, 0.2)],
])
def test_never_settles_or_has_insufficient_hold(rows):
    assert measure_tracking(make_trace(rows)).settling_time_s is None


@pytest.mark.parametrize(("start", "end", "expected"), [
    (-0.1, 0.02, 0.02), (0.1, 0, 0.0), (0, -0.1, None),
])
def test_overshoot_depends_on_initial_side(start, end, expected):
    assert measure_tracking(make_trace([(0, start, 0), (2, end, 0)])).lateral_overshoot_m == expected


def test_already_settled_returns_zero_elapsed_time():
    result = measure_tracking(make_trace([(10, 0, 0), (12, 0, 0)]))
    assert result.settling_time_s == 0.0


def test_rejects_incomplete_or_nonchronological_trace():
    trace = make_trace([(0, 0, 0), (0, 0, 0)])
    with pytest.raises(ValueError, match="completed trace"):
        measure_tracking(trace[:1])
    with pytest.raises(ValueError, match="increasing timestamps"):
        measure_tracking(trace)


def test_saturation_counts_outgoing_ticks_and_uses_their_actual_duration():
    trace = make_trace([(0, 0, 0), (1, 0, 0), (3, 0, 0), (7, 0, 0)])
    limited = DriveCommand(0.05, -1.0, 0.35, -0.25)
    trace = tuple(
        replace(sample, applied_command=limited, saturated=True) if sample.tick in (0, 2) else sample
        for sample in trace
    )
    result = measure_tracking(trace)
    assert result.saturated_ticks == 2
    assert result.saturated_tick_percent == pytest.approx(200 / 3)
    assert result.saturated_duration_s == 5.0
    assert result.max_abs_side_speed_mps == 0.7
    assert result.max_abs_applied_side_speed_mps == 0.7
    all_limited = tuple(replace(s, applied_command=limited, saturated=True) for s in trace[:-1]) + trace[-1:]
    assert measure_tracking(all_limited).max_abs_applied_side_speed_mps == 0.35
