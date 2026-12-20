"""Run a synthetic straight-row recovery scenario and print the endpoint errors."""

from math import degrees, radians

from .kinematics import Pose
from .row_geometry import StraightRow
from .row_simulation import RowSimulation, SimulationConfig


def main() -> None:
    # Match the linearized poles at this experimental speed.
    speed_mps = 0.20
    natural_frequency_radps = 0.8
    damping_ratio = 0.9
    simulation = RowSimulation(SimulationConfig(
        initial_pose=Pose(0.0, 0.15, radians(10)),
        row=StraightRow(0.0, 0.0, 0.0),
        ky=natural_frequency_radps**2 / speed_mps,
        ktheta=2 * damping_ratio * natural_frequency_radps,
        forward_velocity_mps=speed_mps,
        effective_track_m=0.5,  # Synthetic fixture, not a robot measurement.
        dt_s=0.05,
        duration_s=10.0,
    ))
    trace = simulation.run()
    for sample in (trace[0], trace[-1]):
        observation = sample.observation
        print(
            f"t={sample.sim_time_s:5.2f} s | "
            f"lateral={observation.lateral_error_m:+.4f} m | "
            f"heading={degrees(observation.heading_error_rad):+.2f} deg"
        )


if __name__ == "__main__":
    main()
