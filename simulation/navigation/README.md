# SoilMates navigation

This is the headless kinematic foundation for a four-wheel robot that straddles a
cilantro row. One geared motor drives each side; a nominal 1:1 chain couples that
side's front and rear wheels. The model uses one signed ground speed per side.

## Parameter provenance

| Parameter | Value or status |
| --- | --- |
| Wheel diameter / radius / width | 150 / 75 / 45 mm, nominal CAD |
| Wheelbase | 300 mm, nominal CAD; front to rear |
| Front-to-rear chain ratio | 1:1 nominal; separate from the gearbox |
| Longitudinal wheel envelope | 450 mm, derived from wheelbase + diameter |
| Chassis length | 500 mm in the CAD equations; assembled overall length is unverified |
| Track width | Geometric wheel-centre separation is unresolved. The model's effective turning width is a separate input with no default. |
| 20 RPM | Rear-shaft CAD animation setting; about 0.157 m/s at the nominal radius under ideal rolling. No operating limit is inferred. |

Sources: [CAD documentation](../../CAD_Documentation/README.md),
[drivetrain equations](../../Capstone_Robot/Drivetrain/Drivetrain_Equations.txt),
[chassis equations](../../Capstone_Robot/Chassis/Chassis_Equations.txt), and
[mechanism equations](../../Capstone_Robot/Soil_Loosening/loosening_mechanism_equations.txt).
Final chassis dimensions, motor and gearbox specs, mass and inertia, crop-row
dimensions, camera calibration and mount, slip, and soil forces still need to be
established. None are needed for the pose stepper. The test track width, speeds,
and timesteps are analytical fixtures, not robot specifications.

## Frames and motion equations

- World `+x` points down the nominal straight row, `+y` points left of that
  direction, and `+z` is up. In the body frame, `+x` points forward and `+y` left.
- The pose is the ground-plane projection of the midpoint of the four wheel
  centres. Zero heading faces world `+x`; positive yaw turns counterclockwise
  viewed from above. Heading is stored in `[-π, π)`.
- Use metres, seconds and radians. Either side's speed is positive forward.
  Pixel and CAD axis transforms belong outside the motion model.

Let `v_L` and `v_R` be ideal side speeds and `b > 0` the effective track width.
At transverse offsets `+b/2` (left) and `-b/2` (right), yaw subtracts from the
left-side forward speed and adds to the right-side speed. Averaging the two
speeds recovers forward velocity; subtracting recovers yaw rate. Rotating the
body-forward velocity into the world frame gives the pose derivatives:

```text
v_L = v - b * ω / 2                 v_R = v + b * ω / 2
v = (v_R + v_L) / 2                 ω = (v_R - v_L) / b
dx/dt = v cos(θ)                    dy/dt = v sin(θ)      dθ/dt = ω
v_wheel = r * ω_wheel
```

The last conversion takes the **wheel-shaft** angular speed, downstream of the
gearbox. The differential-drive approximation collapses each wheel pair to one
ideal drive line. The four fixed wheels cannot all roll without lateral motion
in a turn: the front and rear contact patches scrub in opposite directions.
Longitudinal slip can also change travelled distance. The effective track width
can be fitted from turning measurements later and need not equal geometric
track. This model assumes planar motion and immediate tracking of side speeds.

## Fixed-step integration

Hold both speeds constant for one tick of duration `h`, so `v` and `ω` are
constant and `θ(t) = θ_k + ωt` over the tick. Integrating the world velocity
gives a translation along the arc chord, with its direction at the midpoint
heading. Using `δ = ωh` and `sinc(a) = sin(a)/a`, with `sinc(0) = 1`:

```text
chord = v h sinc(δ/2)
x_next = x + chord cos(θ + δ/2)
y_next = y + chord sin(θ + δ/2)
θ_next = wrap(θ + δ)
```

This update is exact for a held command up to floating-point error. The sinc
form includes straight motion and avoids cancellation on nearly straight arcs.
The caller supplies the tick size; the stepper does not read a clock. The
closed-loop runner holds the tick size fixed independently of render rate.

## Try it and run the checks

From the repository root with Python 3.11+ and `pytest` installed in your
environment (`python -m pip install pytest`):

```sh
python -m pytest simulation/navigation/tests
```

The kinematics module itself uses only the standard library. For a hand check,
take the synthetic fixture `b = 0.5 m`, `v_L = 0.125 m/s`, `v_R = 0.375 m/s`:
the body travels at 0.25 m/s and turns left at 0.5 rad/s. The radius is 0.5 m,
so after `π` seconds from the origin facing `+x`, the pose is
`(0.5 m, 0.5 m, π/2 rad)`:

```python
from math import pi

from simulation.navigation.kinematics import Pose, step_pose

end = step_pose(Pose(0.0, 0.0, 0.0), 0.125, 0.375, effective_track_m=0.5, dt_s=pi)
```

The tests cover forward and reverse straight travel, stationary pose, spins,
circle endpoints and closure, agreement across tick sizes for a held command,
repeatability, near-straight numerical behaviour, heading wrap, conversions,
and invalid inputs. These checks verify the mathematical implementation.
Row-tracking performance and physical model accuracy need separate tests.

## Proportional straight-row following

`StraightRow` defines a centreline with a point and a travel heading.
`observe_row()` projects the robot's position onto the row's left normal and
wraps robot heading minus row heading to `[-π, π)`. The controller accepts the
resulting `RowObservation`, without needing the pose or the row geometry.

For lateral error `e_y` in metres and heading error `e_theta` in radians,
positive means left of the row or counterclockwise from its travel direction,
respectively. A robot left of the row and pointing parallel to it should turn
right (negative yaw); so should a centred robot pointing left. The two terms
can also oppose one another: as the robot turns toward the row, heading
feedback starts straightening it before it crosses.

```text
omega_cmd = -Ky * e_y - Ktheta * e_theta
```

`Ky` has units rad/(m s), and `Ktheta` has units (rad/s)/rad = 1/s. Both terms
use current errors. Heading feedback adds damping without differentiating a
signal: near alignment, heading is proportional to the lateral error rate at
constant forward speed.

### Why the gains and timestep matter

For a straight row, projecting forward velocity onto the left normal gives
`e_y_dot = v sin(e_theta)`. The row heading is fixed, so `e_theta_dot = omega`
away from the wrap discontinuity. Near alignment `sin(e_theta) ≈ e_theta`.
With constant `v > 0` and the requested yaw applied without limits, the
linearized system is:

```text
d/dt [e_y, e_theta]^T = [[0, v], [-Ky, -Ktheta]] [e_y, e_theta]^T
e_y_ddot + Ktheta e_y_dot + v Ky e_y = 0
s^2 + Ktheta s + v Ky = 0
```

The continuous loop is locally asymptotically stable when `Ktheta > 0` and
`v Ky > 0`. Its natural frequency is `sqrt(v Ky)` and damping ratio is
`Ktheta / (2 sqrt(v Ky))`. Raising `Ky` or `v` at fixed `Ktheta` makes the
response faster in natural frequency but less damped, increasing the tendency
to overshoot or oscillate. Increasing `Ktheta` adds damping, but too much can
make lateral recovery sluggish. At zero speed the robot cannot close a lateral
offset; reversing with the same gains gives a positive continuous pole.

If commands are recomputed every `h` seconds and held between ticks, near
alignment heading ramps linearly during the tick. Integrating the lateral
velocity over that ramp gives the linearized sampled update:

```text
e_y_next     = e_y + v h e_theta + (v h^2 / 2) omega_cmd
e_theta_next = e_theta + h omega_cmd
```

Substituting the feedback law and requiring both discrete poles inside the unit
circle yields `v Ky h^2 / 2 < Ktheta h < 2` for `v`, `Ky`, and `h` positive.
This is a local, unsaturated condition. Exact arc integration in `step_pose()`
does not remove the effect of holding a stale feedback command between samples.

### Interface and hand check

```python
from simulation.navigation.row_following import proportional_command
from simulation.navigation.row_geometry import RowObservation

# Synthetic values for a hand calculation, not tuned robot settings.
command = proportional_command(
    RowObservation(lateral_error_m=0.1, heading_error_rad=0.0),
    ky=2.0,
    ktheta=0.5,
    forward_velocity_mps=0.2,
    effective_track_m=0.5,
)
```

The yaw request is `-0.2 rad/s`. Using `side_speeds_from_twist()` with the
explicit effective track width gives left `0.25 m/s` and right `0.15 m/s`.
The immutable `DriveCommand` reports these requests along with forward velocity
and yaw rate. Inputs must be finite, heading must be in `[-π, π)`, gains must
be nonnegative, and effective track must be positive. A zero forward request
stops both sides even with nonzero tracking errors; a negative request raises
`ValueError`.

Requests are unsaturated. A tight turn may request that the inner side reverse.
If a later caller has an explicit symmetric side-speed cap, it can scale both
requests by the same factor to preserve curvature while reducing speed and yaw
rate. There is no assumed motor limit or default gain.

The navigation test command above also runs the controller checks. Hand-computed
cases verify steering signs, gain contributions, drivetrain conversion,
stationary behaviour, and invalid inputs. Closed-loop convergence and overshoot
require trajectory tests; physical suitability requires hardware validation.

## Headless closed-loop simulation

`RowSimulation` connects `observe_row()`, `proportional_command()`, and
`step_pose()`. At tick `k`, the ground-truth pose determines the observation.
The controller sees only the observation and its settings. The runner holds
the applied left and right speeds for one tick. With limits disabled, these
are the requested side speeds.
Integrating that motion gives the next pose, which determines the next
observation. Shorter ticks let the controller react sooner to changing errors;
exact arc integration alone does not guarantee sampled feedback stability.

`SimulationConfig` takes an initial `Pose`, a `StraightRow`, `ky`, `ktheta`,
`forward_velocity_mps`, `effective_track_m`, `dt_s`, and `duration_s`. Both
timing inputs must be positive and finite. Duration must span a whole number
of ticks (within floating-point tolerance); there is no partial final step.

### Telemetry and visualization interface

| Interface | Behaviour |
| --- | --- |
| `simulation.config` | Immutable scenario settings, including row geometry, gains, and derived `num_steps`. |
| `simulation.current` | Latest immutable `SimulationSample`, available immediately at tick zero. |
| `simulation.step()` | Advances one tick and returns the new sample. At completion it returns the existing terminal sample without advancing. |
| `simulation.run()` | Advances all remaining ticks and returns the complete history, including tick zero. |
| `simulation.history` | Read-only snapshot of all samples recorded so far. |
| `simulation.done` | True at the final tick. |
| `simulation.reset()` | Clears the trace and returns the initial sample for the same configuration. |

Each sample stores `tick`, `sim_time_s = tick * dt_s`, ground-truth `pose`,
`observation` (lateral and heading errors), `command` (requested forward
velocity, yaw rate, and left/right side speeds), `applied_command`, and
`saturated`. The pose and observation are at the recorded time. The commands
describe the **outgoing interval**, from that time until the next sample. The
runner integrates the applied command. A run of `N` steps has `N+1` samples;
the final sample has both commands set to `None` and `saturated=False`.
A UI can pause by not calling `step()`, render `current`,
and draw the trajectory from the recorded poses. Playback speed controls how
often the UI calls `step()`, without changing `dt_s`.

### Run a recovery example

From the repository root:

```sh
python -m simulation.navigation.row_simulation_example
```

The robot starts 0.15 m left of the row and points 10° farther left. It initially
steers right even though its current heading still carries it away from the row.
The script prints the initial and final errors for a 10 s run. The example and
recovery tests use a synthetic speed of 0.20 m/s. Choosing a local natural
frequency of 0.8 rad/s and damping ratio of 0.9 gives `Ky = 3.2 rad/(m s)` and
`Ktheta = 1.44 1/s`. With `dt_s = 0.05`, the sampled stability check is
`0.0008 < 0.072 < 2`. The track width is a test fixture.

The navigation test suite checks timing, telemetry, replay, and trajectory
recovery from several initial misalignments in the ideal model. Convergence in
these scenarios does not establish field requirements or physical robot accuracy.

## Controller gain evaluation

From the repository root, run the 19 named scenarios and export `summary.csv`
and a telemetry CSV per scenario:

```sh
python -m simulation.navigation.evaluate_controller --out simulation/navigation/evaluation-output
```

For report figures, install optional Matplotlib (`python -m pip install
matplotlib`) and add `--plots`. The four SVGs compare gains, initial conditions,
forward speed, and timestep. Each shows the trajectory relative to the row,
both error histories with tolerance bands, and both held side-speed requests.
Generated outputs in `evaluation-output/` are ignored by Git.

### Reading the metrics

- Settling time is measured from the start to the first sample after the last
  out-of-band sample. Both errors must remain within ±30 mm and ±5° through
  the end of the 15 s run, with at least 2 s of observed hold time. The CSV
  separately flags settling by 10 s. These are provisional simulation criteria.
- Maximum absolute lateral error includes the initial offset. Overshoot is
  the greatest sampled excursion to the opposite side of the row from the
  initial offset; it is zero if the row was never crossed and undefined for
  a zero-offset start. RMS lateral error is the square root of the trapezoidal
  time average of squared lateral error.
- Final lateral and heading errors are signed. Peak yaw and side speeds are
  absolute command demands over the outgoing intervals. Empty CSV fields mean
  unavailable or not settled; the terminal telemetry row has no command.
- Peaks and band crossings are measured at ticks, so a coarse timestep can
  miss behaviour between samples. Use both errors to judge recovery: a low
  lateral RMS does not imply that heading stayed under control.

### Results and simulation baseline

At **0.20 m/s** and **0.05 s** per tick, keep **`Ky = 3.2 rad/(m s)`** and
**`Ktheta = 1.44 s⁻¹`** as the simulation baseline. These correspond to
`ωn = 0.8 rad/s` and `ζ = 0.9` in the continuous linear approximation. With
the reference start (+150 mm, +10°), the gain comparison was:

| Case | Settling (s) | Opposite-side overshoot (mm) | Lateral RMS (mm) | Peak yaw (rad/s) | Peak side speed (m/s) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Reference | 4.10 | 0.18 | 52.5 | 0.731 | 0.383 |
| Lower frequency (0.5 rad/s) | 6.20 | 0.21 | 71.0 | 0.345 | 0.286 |
| Higher frequency (1.1 rad/s) | 3.30 | 0.16 | 43.4 | 1.253 | 0.513 |
| Lower damping (0.5) | 4.05 | 25.72 | 49.8 | 0.620 | 0.355 |
| Critical damping (1.0) | 4.15 | 0.00 | 53.7 | 0.759 | 0.390 |
| Higher damping (1.3) | 5.30 | 0.00 | 57.6 | 0.843 | 0.411 |

The higher-frequency case saved 0.80 s but demanded 71% more peak yaw. Lower
damping saved only one tick and crossed 25.72 mm beyond the row. Critical
damping is a close comparison: it eliminated the reference's small sampled
overshoot at a slight increase in settling time and command demand.

- **Initial conditions:** The five additional starts settled in 1.65–4.85 s
  with the reference gains. The ±25° heading-only starts drifted about 42 mm
  sideways despite starting centred. A +300 mm start demanded 0.440 m/s from
  the faster side, compared with 0.383 m/s for the reference start.
- **Forward speed:** At 0.10 m/s, recalculating `Ky` from the same target poles
  reduced settling from 7.20 to 5.00 s but raised peak yaw from 0.731 to
  1.211 rad/s. At 0.30 m/s, recalculating increased settling from 3.20 to
  3.85 s and reduced overshoot from 5.12 to 0.19 mm. Matching linear poles
  does not guarantee identical nonlinear trajectories or actuator demands.
- **Timestep:** Intervals from 0.025 to 0.50 s passed the local sampled
  stability check and settled in 4.00–4.13 s in this experiment. At 1.50 s,
  `Ktheta h = 2.16` exceeds the analytical upper bound of 2. The sampled run
  did not settle and ended with about 159° of heading error.

The analytical condition describes small-error stability; the CSV and figures
describe performance for the tested starts in the ideal simulator. The gains
and command demands do not establish hardware feasibility: effective track,
motor limits, slip, and perception accuracy still need physical measurements.

## Drivetrain speed limits

Set `SimulationConfig.max_side_speed_mps` to a positive finite cap to enable
saturation; the default `None` reproduces the unlimited simulation. The
controller still produces `sample.command` as before. `sample.applied_command`
is equal to it when neither side exceeds the cap, and `sample.saturated` is
true only when the request had to be scaled.

For requested sides `v_L` and `v_R`, let `peak = max(abs(v_L), abs(v_R))`.
When `peak > cap`, apply the same factor `cap / peak` to both sides. Forward
speed `(v_R + v_L) / 2` and yaw rate `(v_R - v_L) / b` shrink together,
preserving their ratio (turning curvature) when forward speed is nonzero.
An in-place turn still has zero translation. For example, at `b = 0.50 m`,
scaling `0.10 / 0.50 m/s` to `0.06 / 0.30 m/s` preserves `2.67 m⁻¹` of
curvature; clipping each side independently to `0.10 / 0.30 m/s` would reduce
it to `2.00 m⁻¹`. This describes one instant: the full trajectory may change
because moving less per tick changes the next tracking errors.

### Reproduce the comparison

From the repository root with optional Matplotlib installed:

```sh
python -m simulation.navigation.evaluate_controller --drivetrain-limits \
  --out simulation/navigation/evaluation-output/drivetrain-limits --plots
```

Open `drivetrain-limits.svg` in the output directory for the trajectory and
error histories. In both speed panels, dashed lines are requests and solid
lines are applied speeds; they overlap when the cap is inactive. `summary.csv`
reports the peak side speeds and saturation counts. The per-tick CSVs include
both commands. The saturated percentage uses outgoing ticks as its denominator;
duration sums the intervals held under saturation. Omit `--plots` for CSV-only
output. The summary's `locally_sampled_stable` column still reports the nominal
**unsaturated** check; it is not a stability result for the capped loop.

### Reference results

These four 15 s runs use the same +150 mm, +10° start, 0.20 m/s cruise request,
0.05 s timestep, and baseline gains. All caps below are synthetic.

| Side cap (m/s) | Peak requested / applied (m/s) | Saturated ticks | Saturated time (s) | Settling (s) | Overshoot (mm) | Lateral RMS (mm) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Unlimited | 0.383 / 0.383 | 0 / 300 (0%) | 0.00 | 4.10 | 0.179 | 52.5 |
| 0.40 | 0.383 / 0.383 | 0 / 300 (0%) | 0.00 | 4.10 | 0.179 | 52.5 |
| 0.30 | 0.383 / 0.300 | 10 / 300 (3.3%) | 0.50 | 4.20 | 0.179 | 53.4 |
| 0.15 | 0.383 / 0.150 | 300 / 300 (100%) | 15.00 | 6.50 | 0.193 | 69.4 |

The 0.40 m/s trace matches the unlimited reference. The 0.30 m/s cap trims the
initial speed demand with a 0.10 s settling penalty in this scenario. The 0.15
m/s cap is below the cruise request, so it stays active after alignment and
delays settling by 2.40 s. This quantifies the simulation trade-off; it does
not establish a physical motor limit.
