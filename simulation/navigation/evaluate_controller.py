"""Run the straight-row controller evaluation and export its results."""

import argparse
import csv
from dataclasses import asdict, dataclass, fields, replace
from math import cos, degrees, radians, sin, sqrt
from pathlib import Path

from .evaluation import SettlingBands, TrackingMetrics, measure_tracking
from .kinematics import Pose
from .row_following import DriveCommand
from .row_geometry import StraightRow
from .row_simulation import RowSimulation, SimulationConfig, SimulationSample


@dataclass(frozen=True)
class Scenario:
    name: str
    group: str
    config: SimulationConfig


def with_targets(config: SimulationConfig, omega_n: float, zeta: float) -> SimulationConfig:
    return replace(config, ky=omega_n**2 / config.forward_velocity_mps, ktheta=2 * zeta * omega_n)


def scenarios() -> tuple[Scenario, ...]:
    reference = with_targets(SimulationConfig(
        initial_pose=Pose(0, 0.15, radians(10)), row=StraightRow(0, 0, 0),
        ky=0, ktheta=0, forward_velocity_mps=0.20, effective_track_m=0.50,
        dt_s=0.05, duration_s=15.0,
    ), 0.8, 0.9)
    cases = [Scenario("reference", "reference", reference)]
    for name, omega_n, zeta in (
        ("frequency-low", 0.5, 0.9), ("frequency-high", 1.1, 0.9),
        ("damping-low", 0.8, 0.5), ("damping-critical", 0.8, 1.0),
        ("damping-high", 0.8, 1.3),
    ):
        cases.append(Scenario(name, "gains", with_targets(reference, omega_n, zeta)))
    for name, lateral_m, heading_deg in (
        ("offset-small", 0.05, 0), ("offset-large", 0.30, 0),
        ("heading-left", 0, 25), ("heading-right", 0, -25), ("pointing-in", 0.15, -25),
    ):
        cases.append(Scenario(name, "initial", replace(
            reference, initial_pose=Pose(0, lateral_m, radians(heading_deg))
        )))
    for label, speed in (("slow", 0.10), ("fast", 0.30)):
        fixed = replace(reference, forward_velocity_mps=speed)
        cases.extend((Scenario(f"{label}-fixed", "speed", fixed),
                      Scenario(f"{label}-retuned", "speed", with_targets(fixed, 0.8, 0.9))))
    for dt_s in (0.025, 0.10, 0.50, 1.50):
        cases.append(Scenario(f"step-{dt_s:g}", "timestep", replace(reference, dt_s=dt_s)))
    return tuple(cases)


def drivetrain_limit_scenarios() -> tuple[Scenario, ...]:
    reference = scenarios()[0]
    return (reference, *(
        Scenario(f"cap-{cap:.2f}", "drivetrain-limits", replace(reference.config, max_side_speed_mps=cap))
        for cap in (0.40, 0.30, 0.15)
    ))


def summary_row(case: Scenario, metrics: TrackingMetrics, bands: SettlingBands) -> dict:
    config = case.config
    v, h = config.forward_velocity_mps, config.dt_s
    omega_n = sqrt(v * config.ky)
    settling = metrics.settling_time_s
    return {
        "scenario": case.name, "group": case.group,
        "initial_x_m": config.initial_pose.x_m, "initial_y_m": config.initial_pose.y_m,
        "initial_theta_rad": config.initial_pose.theta_rad,
        "row_x_m": config.row.x_m, "row_y_m": config.row.y_m,
        "row_heading_rad": config.row.heading_rad,
        "ky": config.ky, "ktheta": config.ktheta,
        "linear_omega_n_radps": omega_n, "linear_zeta": config.ktheta / (2 * omega_n),
        "forward_velocity_mps": v, "effective_track_m": config.effective_track_m,
        "dt_s": h, "duration_s": config.duration_s,
        "lateral_band_m": bands.lateral_m, "heading_band_rad": bands.heading_rad,
        "min_hold_s": bands.min_hold_s,
        "locally_sampled_stable": 0.5 * v * config.ky * h**2 < config.ktheta * h < 2,
        "settled_by_10_s": settling is not None and settling <= 10.0,
        **asdict(metrics),
        "max_side_speed_mps": config.max_side_speed_mps,
    }


def write_trace(path: Path, trace: tuple[SimulationSample, ...]) -> None:
    pose_fields = [field.name for field in fields(trace[0].pose)]
    observation_fields = [field.name for field in fields(trace[0].observation)]
    command_fields = [field.name for field in fields(DriveCommand)]
    applied_fields = [f"applied_{name}" for name in command_fields]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, ["tick", "sim_time_s", *pose_fields,
                                         *observation_fields, *command_fields, *applied_fields, "saturated"])
        writer.writeheader()
        for sample in trace:
            writer.writerow({
                "tick": sample.tick, "sim_time_s": sample.sim_time_s,
                **asdict(sample.pose), **asdict(sample.observation),
                **(asdict(sample.command) if sample.command is not None else {}),
                **({f"applied_{name}": value for name, value in asdict(sample.applied_command).items()}
                   if sample.applied_command is not None else {}),
                "saturated": sample.saturated,
            })


def plot_comparison(
    plt, path: Path, group: str, runs: list[tuple[Scenario, tuple[SimulationSample, ...]]],
    bands: SettlingBands,
) -> None:
    figure, axes = plt.subplots(2, 3, figsize=(13, 7), layout="constrained")
    trajectory, lateral, heading, left, right, legend = axes.flat
    compare_applied = group == "drivetrain-limits"
    for case, trace in runs:
        times = [sample.sim_time_s for sample in trace]
        errors = [sample.observation.lateral_error_m * 1000 for sample in trace]
        row = case.config.row
        along = [(s.pose.x_m - row.x_m) * cos(row.heading_rad)
                 + (s.pose.y_m - row.y_m) * sin(row.heading_rad) for s in trace]
        line, = trajectory.plot(along, [value / 1000 for value in errors], label=case.name)
        color = line.get_color()
        lateral.plot(times, errors, color=color)
        heading.plot(times, [degrees(s.observation.heading_error_rad) for s in trace], color=color)
        # Outgoing commands have one fewer value than the tick boundaries.
        commands = [s.command for s in trace if s.command is not None]
        if compare_applied:
            applied = [s.applied_command for s in trace if s.applied_command is not None]
            left.stairs([c.left_velocity_mps for c in applied], times, baseline=None, color=color)
            right.stairs([c.right_velocity_mps for c in applied], times, baseline=None, color=color)
        style = "--" if compare_applied else "-"
        left.stairs([c.left_velocity_mps for c in commands], times, baseline=None, color=color, linestyle=style)
        right.stairs([c.right_velocity_mps for c in commands], times, baseline=None, color=color, linestyle=style)
    trajectory.axhline(0, color="0.35", linestyle="--", label="row centreline")
    lateral.axhspan(-bands.lateral_m * 1000, bands.lateral_m * 1000, color="0.9", zorder=0)
    heading.axhspan(-degrees(bands.heading_rad), degrees(bands.heading_rad), color="0.9", zorder=0)
    trajectory.set(xlabel="Along-row position (m)", ylabel="Lateral position (m)")
    speed_label = "speed" if compare_applied else "speed request"
    for axis, ylabel in zip((lateral, heading, left, right), (
        "Lateral error (mm)", "Heading error (deg)", f"Left {speed_label} (m/s)",
        f"Right {speed_label} (m/s)",
    ), strict=True):
        axis.set(xlabel="Simulation time (s)", ylabel=ylabel)
    legend.axis("off")
    legend.legend(*trajectory.get_legend_handles_labels(), loc="center", frameon=False)
    key = "Shading: provisional error bands"
    if compare_applied:
        key += "\nSpeed: dashed = requested, solid = applied"
    legend.set_title(key, fontsize="medium")
    figure.suptitle(f"Proportional row following: {group} (ideal simulation)")
    figure.savefig(path, metadata={"Date": None})
    plt.close(figure)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path, help="directory for generated results")
    parser.add_argument("--plots", action="store_true", help="also export SVG comparisons (requires matplotlib)")
    parser.add_argument("--drivetrain-limits", action="store_true", help="compare the reference run with three synthetic caps")
    args = parser.parse_args()
    if args.plots:
        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            parser.error("--plots requires Matplotlib; install it with python -m pip install matplotlib")
        matplotlib.rcParams["svg.hashsalt"] = "soilmates-controller-evaluation"

    args.out.mkdir(parents=True, exist_ok=True)
    bands = SettlingBands()
    rows = []
    runs = []
    cases = drivetrain_limit_scenarios() if args.drivetrain_limits else scenarios()
    for case in cases:
        trace = RowSimulation(case.config).run()
        rows.append(summary_row(case, measure_tracking(trace, bands), bands))
        write_trace(args.out / f"{case.name}.csv", trace)
        runs.append((case, trace))
    with (args.out / "summary.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    if args.plots:
        groups = ("drivetrain-limits",) if args.drivetrain_limits else ("gains", "initial", "speed", "timestep")
        for group in groups:
            plot_comparison(plt, args.out / f"{group}.svg", group,
                            [run for run in runs if run[0].group in ("reference", group)], bands)
    print(f"Wrote {len(runs)} scenarios and summary.csv to {args.out}")


if __name__ == "__main__":
    main()
