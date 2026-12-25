from math import inf, nan

import pytest

from simulation.navigation.drivetrain_limits import limit_side_speeds
from simulation.navigation.kinematics import twist_from_side_speeds


@pytest.mark.parametrize("left,right", [(0.0, 0.0), (0.1, -0.2), (0.3, -0.3)])
def test_commands_within_or_at_limit_pass_through(left, right):
    applied = limit_side_speeds(left, right, max_side_speed_mps=0.3)
    assert (applied.left_velocity_mps, applied.right_velocity_mps) == (left, right)
    assert applied.scale == 1.0
    assert not applied.saturated


@pytest.mark.parametrize("left,right,expected", [
    (0.1, 0.5, (0.06, 0.3)), (-0.5, -0.1, (-0.3, -0.06)),
    (-0.5, 0.1, (-0.3, 0.06)), (0.5, -0.5, (0.3, -0.3)),
    (0.0, -0.5, (0.0, -0.3)),
])
def test_saturation_preserves_signed_pair_and_turn_geometry(left, right, expected):
    applied = limit_side_speeds(left, right, max_side_speed_mps=0.3)
    actual = applied.left_velocity_mps, applied.right_velocity_mps
    assert actual == pytest.approx(expected)
    assert max(map(abs, actual)) == 0.3
    assert applied.saturated
    assert applied.scale == pytest.approx(0.6)
    v, yaw = twist_from_side_speeds(left, right, effective_track_m=0.5)
    applied_v, applied_yaw = twist_from_side_speeds(*actual, effective_track_m=0.5)
    if v == 0.0:
        assert applied_v == 0.0
        assert applied_yaw * yaw > 0.0
    else:
        assert applied_yaw / applied_v == pytest.approx(yaw / v)


@pytest.mark.parametrize("cap", [0.0, -0.1, inf, -inf, nan])
def test_invalid_caps_are_rejected(cap):
    with pytest.raises(ValueError, match="max_side_speed_mps"):
        limit_side_speeds(0.0, 0.0, max_side_speed_mps=cap)


@pytest.mark.parametrize("left,right", [(nan, 0.0), (0.0, inf)])
def test_nonfinite_requests_are_rejected(left, right):
    with pytest.raises(ValueError, match="requested side speeds"):
        limit_side_speeds(left, right, max_side_speed_mps=0.3)
