# SoilMates navigation — Milestone 1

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
The caller supplies the tick size; the stepper does not read a clock. A future
runner will hold the tick size fixed independently of render rate.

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
