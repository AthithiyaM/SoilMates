from math import inf, nan, pi

import pytest

from simulation.navigation.kinematics import (
    Pose,
    side_speeds_from_twist,
    step_pose,
    twist_from_side_speeds,
    wheel_linear_speed,
)


# Analytical test fixture, not a measurement or a proposed design dimension.
TEST_TRACK_M = 0.5
ABS_TOL = 1e-12  # metres or radians for these order-one test cases


def assert_pose(actual: Pose, expected: tuple[float, float, float]) -> None:
    assert (actual.x_m, actual.y_m, actual.theta_rad) == pytest.approx(
        expected, abs=ABS_TOL, rel=0.0
    )


@pytest.mark.parametrize("speed_mps", [0.25, -0.25])
def test_equal_side_speeds_at_nonzero_heading(speed_mps):
    start = Pose(2.0, -1.0, pi / 2)
    end = step_pose(start, speed_mps, speed_mps, effective_track_m=TEST_TRACK_M, dt_s=2.0)
    assert_pose(end, (2.0, -1.0 + 2.0 * speed_mps, pi / 2))


@pytest.mark.parametrize("direction", [1, -1])
def test_in_place_rotation(direction):
    start = Pose(2.0, -1.0, 0.0)
    end = step_pose(
        start, -0.125 * direction, 0.125 * direction,
        effective_track_m=TEST_TRACK_M, dt_s=pi,
    )
    assert_pose(end, (2.0, -1.0, direction * pi / 2))


def test_zero_side_speeds_leave_pose_exactly_stationary():
    start = Pose(2.0, -1.0, 0.3)
    assert step_pose(start, 0.0, 0.0, effective_track_m=TEST_TRACK_M, dt_s=0.01) == start


@pytest.mark.parametrize("direction", [1, -1])
def test_quarter_circle_with_unequal_speeds(direction):
    # v = 0.25 m/s, |yaw rate| = 0.5 rad/s, so the radius is 0.5 m.
    left = 0.25 - direction * 0.125
    right = 0.25 + direction * 0.125
    end = step_pose(Pose(0.0, 0.0, 0.0), left, right, effective_track_m=TEST_TRACK_M, dt_s=pi)
    assert_pose(end, (0.5, direction * 0.5, direction * pi / 2))


def test_fixed_steps_close_a_circle_and_match_a_single_held_input_step():
    start = Pose(1.0, -2.0, 0.7)
    num_steps = 512
    dt_s = 4 * pi / num_steps  # full circle at 0.5 rad/s

    def run():
        pose = start
        for _ in range(num_steps):
            pose = step_pose(pose, 0.125, 0.375, effective_track_m=TEST_TRACK_M, dt_s=dt_s)
        return pose

    end = run()
    single = step_pose(start, 0.125, 0.375, effective_track_m=TEST_TRACK_M, dt_s=4 * pi)
    assert_pose(end, (start.x_m, start.y_m, start.theta_rad))
    assert_pose(end, (single.x_m, single.y_m, single.theta_rad))
    assert end == run()


def test_near_straight_motion_preserves_tiny_lateral_displacement():
    # v = 0.5 m/s and yaw rate is about 2e-12 rad/s. For a one-second
    # tick from heading zero, y is approximately v * yaw_rate / 2.
    end = step_pose(
        Pose(0.0, 0.0, 0.0), 0.5, 0.5 + 1e-12, effective_track_m=TEST_TRACK_M, dt_s=1.0
    )
    assert end.x_m == pytest.approx(0.5, abs=ABS_TOL, rel=0.0)
    assert end.y_m == pytest.approx(5e-13, abs=0.0, rel=1e-4)
    assert end.theta_rad == pytest.approx(2e-12, abs=0.0, rel=1e-4)


def test_heading_wrap_on_construction_and_during_step():
    assert Pose(0.0, 0.0, pi).theta_rad == -pi
    start = Pose(0.0, 0.0, 3 * pi / 4)
    end = step_pose(start, -0.125, 0.125, effective_track_m=TEST_TRACK_M, dt_s=pi)
    assert_pose(end, (0.0, 0.0, -3 * pi / 4))


def test_forward_and_inverse_drive_conversions():
    assert twist_from_side_speeds(-0.125, 0.375, effective_track_m=TEST_TRACK_M) == (0.125, 1.0)
    assert side_speeds_from_twist(0.125, 1.0, effective_track_m=TEST_TRACK_M) == (-0.125, 0.375)


def test_wheel_speed_conversion_preserves_direction():
    assert wheel_linear_speed(-2.0, wheel_radius_m=0.075) == pytest.approx(-0.15)


@pytest.mark.parametrize("invalid", [0.0, -1.0, inf, -inf, nan])
def test_track_timestep_and_radius_must_be_finite_and_positive(invalid):
    start = Pose(0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="effective_track_m"):
        step_pose(start, 0.0, 0.0, effective_track_m=invalid, dt_s=1.0)
    with pytest.raises(ValueError, match="dt_s"):
        step_pose(start, 0.0, 0.0, effective_track_m=TEST_TRACK_M, dt_s=invalid)
    with pytest.raises(ValueError, match="wheel_radius_m"):
        wheel_linear_speed(1.0, wheel_radius_m=invalid)


def test_nonfinite_pose_and_speed_inputs_are_rejected():
    with pytest.raises(ValueError, match="theta_rad"):
        Pose(0.0, 0.0, nan)
    with pytest.raises(ValueError, match="right_velocity_mps"):
        twist_from_side_speeds(0.0, inf, effective_track_m=TEST_TRACK_M)
    with pytest.raises(ValueError, match="forward_velocity_mps"):
        side_speeds_from_twist(nan, 0.0, effective_track_m=TEST_TRACK_M)
    with pytest.raises(ValueError, match="wheel_angular_speed_radps"):
        wheel_linear_speed(inf, wheel_radius_m=0.075)
