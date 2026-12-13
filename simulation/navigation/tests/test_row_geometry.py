from math import atan2, inf, nan, pi, radians

import pytest

from simulation.navigation.kinematics import Pose
from simulation.navigation.row_geometry import StraightRow, observe_row


@pytest.mark.parametrize("offset_m", [0.0, 0.25, -0.25])
def test_horizontal_row_uses_signed_offset_from_centreline(offset_m):
    row = StraightRow(2.0, 1.0, 0.0)
    observation = observe_row(row, Pose(5.0, 1.0 + offset_m, 0.0))
    assert observation.lateral_error_m == offset_m
    assert observation.heading_error_rad == 0.0


def test_rotated_row_projects_perpendicular_distance_and_ignores_along_row_motion():
    # The row follows a 3-4-5 triangle. Moving (-4, 3) is five metres left;
    # moving another (6, 8) along the row leaves that offset unchanged.
    row = StraightRow(2.0, -1.0, atan2(4.0, 3.0))
    for x_m, y_m, expected_m in [(-2.0, 2.0, 5.0), (4.0, 10.0, 5.0), (6.0, -4.0, -5.0)]:
        observation = observe_row(row, Pose(x_m, y_m, row.heading_rad))
        assert observation.lateral_error_m == pytest.approx(expected_m)
        assert observation.heading_error_rad == 0.0


@pytest.mark.parametrize(
    ("row_deg", "robot_deg", "error_deg"),
    [(30, 45, 15), (30, 15, -15), (179, -179, 2), (-179, 179, -2), (-180, 0, -180)],
)
def test_heading_error_is_signed_and_wraps_to_the_shortest_angle(row_deg, robot_deg, error_deg):
    row = StraightRow(0.0, 0.0, radians(row_deg))
    observation = observe_row(row, Pose(0.0, 0.0, radians(robot_deg)))
    assert observation.heading_error_rad == pytest.approx(radians(error_deg))


def test_row_heading_uses_the_same_interval_as_pose():
    assert StraightRow(0.0, 0.0, pi).heading_rad == -pi


@pytest.mark.parametrize(
    ("x_m", "y_m", "heading_rad", "field"),
    [(nan, 0.0, 0.0, "x_m"), (0.0, inf, 0.0, "y_m"), (0.0, 0.0, -inf, "heading_rad")],
)
def test_row_inputs_must_be_finite(x_m, y_m, heading_rad, field):
    with pytest.raises(ValueError, match=field):
        StraightRow(x_m, y_m, heading_rad)
