from math import inf, nan, pi

import pytest

from simulation.navigation.row_following import DriveCommand, proportional_command
from simulation.navigation.row_geometry import RowObservation


# Synthetic fixtures chosen for hand calculations, not tuned robot settings.
SETTINGS = dict(ky=2.0, ktheta=0.5, forward_velocity_mps=0.2, effective_track_m=0.5)


def test_zero_errors_request_equal_forward_speeds():
    command = proportional_command(RowObservation(0.0, 0.0), **SETTINGS)
    assert command == DriveCommand(0.2, 0.0, 0.2, 0.2)


@pytest.mark.parametrize(
    ("lateral_m", "heading_rad", "yaw_radps", "left_mps", "right_mps"),
    [
        (0.1, 0.0, -0.2, 0.25, 0.15),  # Left of row: steer right.
        (-0.1, 0.0, 0.2, 0.15, 0.25),
        (0.0, 0.4, -0.2, 0.25, 0.15),  # Centred but pointing left: steer right.
        (0.0, -0.4, 0.2, 0.15, 0.25),
        (0.1, 0.4, -0.4, 0.30, 0.10),  # The terms reinforce each other.
        (0.1, -0.2, -0.1, 0.225, 0.175),  # Heading feedback reduces the right turn.
        (0.1, -0.4, 0.0, 0.20, 0.20),  # The terms cancel.
        (0.5, 0.0, -1.0, 0.45, -0.05),  # Uncapped request; inner side reverses.
    ],
)
def test_signed_errors_produce_expected_drivetrain_commands(
    lateral_m, heading_rad, yaw_radps, left_mps, right_mps
):
    command = proportional_command(RowObservation(lateral_m, heading_rad), **SETTINGS)
    assert command.forward_velocity_mps == 0.2
    assert command.yaw_rate_radps == pytest.approx(yaw_radps)
    assert command.left_velocity_mps == pytest.approx(left_mps)
    assert command.right_velocity_mps == pytest.approx(right_mps)


@pytest.mark.parametrize(("ky", "ktheta", "yaw_radps"), [(0.0, 0.5, 0.1), (2.0, 0.0, -0.2), (4.0, 0.5, -0.3)])
def test_gains_independently_change_steering(ky, ktheta, yaw_radps):
    settings = SETTINGS | dict(ky=ky, ktheta=ktheta)
    command = proportional_command(RowObservation(0.1, -0.2), **settings)
    assert command.yaw_rate_radps == pytest.approx(yaw_radps)


def test_effective_track_changes_side_speeds_but_not_requested_yaw():
    settings = SETTINGS | dict(effective_track_m=1.0)
    command = proportional_command(RowObservation(0.1, 0.0), **settings)
    assert command.yaw_rate_radps == pytest.approx(-0.2)
    assert command.left_velocity_mps == pytest.approx(0.30)
    assert command.right_velocity_mps == pytest.approx(0.10)


def test_zero_forward_speed_stops_even_with_tracking_errors():
    settings = SETTINGS | dict(forward_velocity_mps=0.0)
    command = proportional_command(RowObservation(0.1, -0.2), **settings)
    assert command == DriveCommand(0.0, 0.0, 0.0, 0.0)


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("ky", -1.0), ("ky", nan), ("ktheta", -1.0), ("ktheta", inf),
        ("forward_velocity_mps", -0.2), ("forward_velocity_mps", inf),
        ("effective_track_m", 0.0), ("effective_track_m", -1.0), ("effective_track_m", nan),
    ],
)
def test_invalid_settings_raise_value_error(field, value):
    with pytest.raises(ValueError, match=field):
        proportional_command(RowObservation(0.0, 0.0), **(SETTINGS | {field: value}))


@pytest.mark.parametrize(
    ("observation", "field"),
    [
        (RowObservation(inf, 0.0), "lateral_error_m"),
        (RowObservation(0.0, nan), "heading_error_rad"),
        (RowObservation(0.0, inf), "heading_error_rad"),
        (RowObservation(0.0, pi), "heading_error_rad"),
        (RowObservation(0.0, -pi - 0.01), "heading_error_rad"),
    ],
)
def test_invalid_observations_raise_value_error(observation, field):
    with pytest.raises(ValueError, match=field):
        proportional_command(observation, **SETTINGS)


def test_negative_pi_is_a_valid_heading_error():
    command = proportional_command(RowObservation(0.0, -pi), **SETTINGS)
    assert command.yaw_rate_radps == pytest.approx(pi / 2)
