from dataclasses import replace
from math import inf, nan, pi, radians

import pytest

from simulation.navigation.kinematics import Pose, step_pose
from simulation.navigation.row_following import DriveCommand
from simulation.navigation.row_geometry import StraightRow
from simulation.navigation.row_simulation import RowSimulation, SimulationConfig


@pytest.fixture
def config():
    # Synthetic fixtures: target natural frequency 0.8 rad/s and damping 0.9.
    speed = 0.20
    omega_n = 0.8
    zeta = 0.9
    return SimulationConfig(
        initial_pose=Pose(0.0, 0.0, 0.0),
        row=StraightRow(0.0, 0.0, 0.0),
        ky=omega_n**2 / speed,
        ktheta=2 * zeta * omega_n,
        forward_velocity_mps=speed,
        effective_track_m=0.5,
        dt_s=0.05,
        duration_s=10.0,
    )


def test_aligned_robot_stays_on_the_row_with_equal_side_speeds(config):
    trace = RowSimulation(config).run()
    for sample in trace:
        assert sample.pose.x_m == pytest.approx(0.2 * sample.sim_time_s)
        assert sample.pose.y_m == sample.pose.theta_rad == 0.0
        assert sample.observation.lateral_error_m == sample.observation.heading_error_rad == 0.0
    assert all(sample.command == DriveCommand(0.2, 0.0, 0.2, 0.2) for sample in trace[:-1])


@pytest.mark.parametrize(
    ("offset_m", "heading_deg", "steering_sign"),
    [(0.15, 0, -1), (-0.15, 0, 1), (0, 10, -1), (0, -10, 1), (0.15, 10, -1)],
)
def test_recovers_from_initial_tracking_errors(config, offset_m, heading_deg, steering_sign):
    config = replace(config, initial_pose=Pose(0.0, offset_m, radians(heading_deg)))
    trace = RowSimulation(config).run()
    first_command = trace[0].command
    assert first_command is not None
    assert steering_sign * first_command.yaw_rate_radps > 0.0
    # Both errors stay small over the final second, rather than just crossing zero.
    for sample in trace[-21:]:
        assert abs(sample.observation.lateral_error_m) < 0.005
        assert abs(sample.observation.heading_error_rad) < radians(1)
    assert trace[-1].pose.x_m > 1.0


def test_rotated_row_has_equivalent_recovery_in_its_own_frame(config):
    straight = RowSimulation(replace(config, initial_pose=Pose(0.0, 0.15, 0.1))).run()
    rotated = RowSimulation(replace(
        config, row=StraightRow(1.0, 2.0, pi / 2), initial_pose=Pose(0.85, 2.0, pi / 2 + 0.1)
    )).run()
    for base, turned in zip(straight, rotated, strict=True):
        assert turned.pose.x_m == pytest.approx(1.0 - base.pose.y_m)
        assert turned.pose.y_m == pytest.approx(2.0 + base.pose.x_m)
        assert turned.observation.lateral_error_m == pytest.approx(base.observation.lateral_error_m)
        assert turned.observation.heading_error_rad == pytest.approx(base.observation.heading_error_rad)


def test_zero_forward_speed_holds_misaligned_pose(config):
    initial = Pose(1.0, -0.1, 0.3)
    trace = RowSimulation(replace(config, initial_pose=initial, forward_velocity_mps=0.0)).run()
    assert all(sample.pose == initial and sample.observation == trace[0].observation for sample in trace)
    assert all(sample.command == DriveCommand(0.0, 0.0, 0.0, 0.0) for sample in trace[:-1])


def test_telemetry_records_pose_measurement_and_outgoing_command_at_each_tick(config):
    config = replace(config, initial_pose=Pose(1.0, 0.1, 0.0), dt_s=0.1, duration_s=0.3)
    simulation = RowSimulation(config)
    assert simulation.current.tick == 0
    assert not simulation.done
    trace = simulation.run()
    assert [sample.tick for sample in trace] == [0, 1, 2, 3]
    assert [sample.sim_time_s for sample in trace] == pytest.approx([0.0, 0.1, 0.2, 0.3])
    first_command = trace[0].command
    assert first_command is not None
    assert first_command.yaw_rate_radps == pytest.approx(-0.32)
    assert first_command.left_velocity_mps == pytest.approx(0.28)
    assert first_command.right_velocity_mps == pytest.approx(0.12)
    for sample, following in zip(trace[:-1], trace[1:], strict=True):
        command = sample.command
        assert command is not None
        assert following.pose == step_pose(
            sample.pose, command.left_velocity_mps, command.right_velocity_mps,
            effective_track_m=config.effective_track_m, dt_s=config.dt_s,
        )
    for sample in trace:
        assert sample.observation.lateral_error_m == sample.pose.y_m
        assert sample.observation.heading_error_rad == sample.pose.theta_rad
    assert simulation.done
    assert trace[-1].command is None
    assert simulation.step() == trace[-1]
    assert simulation.run() == trace


def test_manual_steps_batch_runs_and_reset_are_deterministic(config):
    config = replace(config, initial_pose=Pose(0.0, -0.15, 0.1))
    simulation = RowSimulation(config)
    initial_history = simulation.history
    for _ in range(config.num_steps):
        simulation.step()
    full_history = simulation.history
    assert full_history == RowSimulation(config).run()
    assert simulation.reset() == full_history[0]
    assert simulation.history == initial_history == full_history[:1]
    assert not simulation.done
    simulation.step()
    assert simulation.run() == full_history


@pytest.mark.parametrize(
    ("field", "value"),
    [("dt_s", 0), ("dt_s", -0.05), ("dt_s", nan), ("duration_s", 0),
     ("duration_s", inf), ("duration_s", 0.001), ("duration_s", 0.16)],
)
def test_invalid_timing_is_rejected(config, field, value):
    with pytest.raises(ValueError, match=field):
        replace(config, **{field: value})


@pytest.mark.parametrize(
    ("field", "value"), [("ky", -1), ("ktheta", nan), ("forward_velocity_mps", -1),
                          ("effective_track_m", 0)],
)
def test_runner_validates_controller_settings_on_initialization(config, field, value):
    with pytest.raises(ValueError, match=field):
        RowSimulation(replace(config, **{field: value}))


@pytest.mark.parametrize("cap", [0.0, -0.3, inf, nan])
def test_invalid_side_speed_limits_are_rejected(config, cap):
    with pytest.raises(ValueError, match="max_side_speed_mps"):
        replace(config, max_side_speed_mps=cap)


def test_inactive_cap_reproduces_the_unlimited_trace(config):
    config = replace(config, initial_pose=Pose(0.0, 0.15, radians(10)))
    unlimited = RowSimulation(config).run()
    assert RowSimulation(replace(config, max_side_speed_mps=0.4)).run() == unlimited
    assert all(s.command == s.applied_command and not s.saturated for s in unlimited)


def test_limited_simulation_uses_applied_speeds_for_the_outgoing_tick(config):
    # The aligned robot requests 0.20 m/s per side but moves at 0.15 m/s.
    simulation = RowSimulation(replace(config, duration_s=0.1, max_side_speed_mps=0.15))
    start = simulation.current
    assert start.command == DriveCommand(0.2, 0.0, 0.2, 0.2)
    assert start.applied_command == DriveCommand(0.15, 0.0, 0.15, 0.15)
    assert start.saturated
    assert simulation.step().pose.x_m == pytest.approx(0.0075)
    end = simulation.step()
    assert end.pose.x_m == pytest.approx(0.015)
    assert end.command is end.applied_command is None
    assert not end.saturated


def test_limited_turn_reports_the_applied_yaw_and_side_speeds(config):
    config = replace(config, initial_pose=Pose(0.0, 0.15, 0.0), max_side_speed_mps=0.24)
    simulation = RowSimulation(config)
    start = simulation.current
    assert start.saturated
    # Requested left/right 0.32/0.08 scale by 0.75 to 0.24/0.06.
    assert start.command.yaw_rate_radps == pytest.approx(-0.48)
    applied = start.applied_command
    assert applied.left_velocity_mps == pytest.approx(0.24)
    assert applied.right_velocity_mps == pytest.approx(0.06)
    assert applied.forward_velocity_mps == pytest.approx(0.15)
    assert applied.yaw_rate_radps == pytest.approx(-0.36)
    assert simulation.step().pose.theta_rad == pytest.approx(-0.018)
