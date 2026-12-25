"""Fixed-step, headless simulation of proportional straight-row tracking."""

from dataclasses import dataclass, field
from math import isclose, isfinite

from .drivetrain_limits import limit_side_speeds
from .kinematics import Pose, step_pose, twist_from_side_speeds
from .row_following import DriveCommand, proportional_command
from .row_geometry import RowObservation, StraightRow, observe_row


@dataclass(frozen=True)
class SimulationConfig:
    """Initial conditions, controller settings and fixed-step run length."""

    initial_pose: Pose
    row: StraightRow
    ky: float
    ktheta: float
    forward_velocity_mps: float
    effective_track_m: float
    dt_s: float
    duration_s: float
    max_side_speed_mps: float | None = None
    num_steps: int = field(init=False)

    def __post_init__(self) -> None:
        cap = self.max_side_speed_mps
        if cap is not None and (not isfinite(cap) or cap <= 0.0):
            raise ValueError("max_side_speed_mps must be finite and positive")
        if not isfinite(self.dt_s) or self.dt_s <= 0.0:
            raise ValueError("dt_s must be finite and positive")
        if not isfinite(self.duration_s) or self.duration_s <= 0.0:
            raise ValueError("duration_s must be finite and positive")
        ticks = self.duration_s / self.dt_s
        if not isfinite(ticks):
            raise ValueError("duration_s / dt_s must be finite")
        num_steps = round(ticks)
        if num_steps < 1 or not isclose(ticks, num_steps, abs_tol=1e-9, rel_tol=0.0):
            raise ValueError("duration_s must be a positive whole number of timesteps")
        object.__setattr__(self, "num_steps", num_steps)


@dataclass(frozen=True)
class SimulationSample:
    """Pose and observation at a tick, plus the command for its outgoing interval."""

    tick: int
    sim_time_s: float
    pose: Pose
    observation: RowObservation
    command: DriveCommand | None  # Requested command; None at the terminal sample.
    applied_command: DriveCommand | None = None
    saturated: bool = False

    def __post_init__(self) -> None:
        # Older callers that supply only a request represent an unlimited sample.
        if self.applied_command is None:
            object.__setattr__(self, "applied_command", self.command)


class RowSimulation:
    """Advance the ideal robot on demand, with no wall-clock dependency."""

    def __init__(self, config: SimulationConfig) -> None:
        self._config = config
        self.reset()

    @property
    def config(self) -> SimulationConfig:
        return self._config

    @property
    def current(self) -> SimulationSample:
        return self._history[-1]

    @property
    def history(self) -> tuple[SimulationSample, ...]:
        """Return a read-only snapshot of the complete trace so far."""
        return tuple(self._history)

    @property
    def done(self) -> bool:
        return self.current.tick == self.config.num_steps

    def _sample(self, tick: int, pose: Pose) -> SimulationSample:
        config = self.config
        observation = observe_row(config.row, pose)
        command = None
        if tick < config.num_steps:
            command = proportional_command(
                observation,
                ky=config.ky,
                ktheta=config.ktheta,
                forward_velocity_mps=config.forward_velocity_mps,
                effective_track_m=config.effective_track_m,
            )
        applied_command = command
        saturated = False
        if command is not None and config.max_side_speed_mps is not None:
            limited = limit_side_speeds(
                command.left_velocity_mps, command.right_velocity_mps,
                max_side_speed_mps=config.max_side_speed_mps,
            )
            saturated = limited.saturated
            if saturated:
                left, right = limited.left_velocity_mps, limited.right_velocity_mps
                forward, yaw = twist_from_side_speeds(left, right, effective_track_m=config.effective_track_m)
                applied_command = DriveCommand(forward, yaw, left, right)
        return SimulationSample(tick, tick * config.dt_s, pose, observation, command, applied_command, saturated)

    def reset(self) -> SimulationSample:
        """Restore tick zero and start a fresh history with the same config."""
        initial = self._sample(0, self.config.initial_pose)
        self._history = [initial]
        return initial

    def step(self) -> SimulationSample:
        """Apply the current command and return the next sample, or stay at the end."""
        current = self.current
        command = current.applied_command
        if command is None:
            return current
        pose = step_pose(
            current.pose,
            command.left_velocity_mps,
            command.right_velocity_mps,
            effective_track_m=self.config.effective_track_m,
            dt_s=self.config.dt_s,
        )
        next_sample = self._sample(current.tick + 1, pose)
        self._history.append(next_sample)
        return next_sample

    def run(self) -> tuple[SimulationSample, ...]:
        """Run the remaining ticks and return the complete trace from tick zero."""
        while not self.done:
            self.step()
        return self.history
