# Generating Robogami descriptions

## Generate custom Robogami description

To control a Robogami module with dimensions different from the ones indicated in the [robogami_config_baseline.yaml](../etc/robogami_config_baseline.yaml), follow these steps:

`leg_width`, `leg_length` and `leg_angle` refer to one leg's 2D outline (top view) -- `leg_angle` controls how pointed the leg's far tip is (0 = flat/blunt end, larger = sharper point). See panel (d) of [doc/robogami_dimensions.png](../doc/robogami_dimensions.png) (note: that figure is generated against the [system-identified configs](#three-motor-variants)' `leg_side_length`-based convention, not `leg_angle` directly -- see [System-identified Robogami description](#system-identified-robogami-description) below for why).

1. Copy [robogami_config_baseline.yaml](../etc/robogami_config_baseline.yaml) to a new file named `robogami_config_<yours>.yaml` and specify your Robogami module's dimensions in it
1. Run the [URDF generating script](generate_robot_description.py) from inside `src/`:
`python3 generate_robot_description.py ../etc/robogami_config_<yours>.yaml`
1. Rebuild ROS2 workspace to install new robot description `colcon build`
1. (Recommended) See how it worked out: `ros2 launch robogami_description show_urdf.py urdf_file:=$(ros2 pkg prefix robogami_description)/share/robogami_description/urdf/robogami_<yours>.urdf`

## System-identified Robogami description

[generate_robot_description_detailed.py](generate_robot_description_detailed.py), driven by
the [three motor-variant configs](#three-motor-variants) below, is a from-scratch variant being
refined incrementally as system identification on the real hardware gives better
dimensions/weights, replacing `generate_robot_description.py`'s design/nominal values one piece
at a time. Unlike the baseline script (which reuses one
hexagon mesh/mass for both the base and top plates), base and top are generated as independent
meshes, each with its own thickness, mass, inertia and convex hull.

Collision hulls (`convex/<model>/`): the plates are hexagonal prisms from the six outline corners (12 vertices,
20 triangles; the same volume as the mesh's convex hull, without the hole and edge points), the legs pentagon
prisms (10 vertices, 16 triangles; the `leg*top` hulls are copies of the leg hull). Hulls are in the mesh's own frame,
without the links' visual offsets: mc_rtc places each hull at its link's visual origin itself.

Generate a variant's URDF from inside `src/`, e.g.:
```
python3 generate_robot_description_detailed.py ../etc/robogami_config_small.yaml
```

### What to measure: `hexagon_side`, `leg_length`, `leg_width`, `leg_side_length`

These four are the ruler-only measurements `generate_robot_description_detailed.py` needs for
the hexagon plates and one leg -- `leg_side_length` is how far the leg's parallel-sided section
runs before it starts tapering to a point (measure to the "shoulder" where the two long edges
stop being parallel). `leg_angle` isn't a config value here: it can't be measured directly
without a protractor, so the script computes it internally from these four instead -- not shown
below since it's never something you measure or provide yourself. Panels (a) and (d) of the
figure below show where each of them is measured.

### Where every config dimension is

[plot_robogami_dimensions.py](plot_robogami_dimensions.py) draws the generated URDF in its
closed-chain stance and marks where every dimension entry in the config is (leg, plates, motor
mount, top hinge). The entries are the same for every variant (their values are in each config);
the shapes are drawn to scale from whichever config is passed (default: small). Run it with ROS
sourced, after generating the URDF, e.g.
`python3 plot_robogami_dimensions.py ../etc/robogami_config_small.yaml`:

![robogami dimensions](../doc/robogami_dimensions.png)

### How `density` was determined

The base and top hexagon plates' masses were measured directly (34g and 15g), each at its own
measured thickness (`base_hexagon_thickness` = 3mm, `top_hexagon_thickness` = 1.3mm). Dividing
each measured mass by its plate's volume (at `hexagon_side` = 0.065m, still an unmeasured
placeholder) gives two independent density estimates:

- base: 34g / vol(thickness=3mm) &rarr; 1.0325 g/cm&sup3;
- top: 15g / vol(thickness=1.3mm) &rarr; 1.0512 g/cm&sup3;

These two estimates, derived completely independently from two different plates, are within
1.8% of each other -- strong evidence the base and top plates are the same material, and that an
earlier ~17.5% mass mismatch (using the old nominal `density: 1.25 g/cm^3`) was mostly a bad
density value rather than unmodeled holes or a wrong `hexagon_side`. The config uses their
average, 1.0418 g/cm&sup3;, as one shared `density` for base/top/leg. If `hexagon_side` turns out
to be different once measured, both estimates above (and this average) should be recomputed
against the corrected volumes.

### Three motor variants

Robogami comes in three variants, each built around a different servo motor with its own
mass, dimensions, stall torque and no-load speed. Each has its own config; the three are
otherwise identical (same unmeasured placeholders for everything that isn't motor-specific):

| Variant | Config | Motor mass | Stall torque | No-load speed |
| --- | --- | --- | --- | --- |
| small | [robogami_config_small.yaml](../etc/robogami_config_small.yaml) | 23g | 0.92 Nm @ 11.1V | 65 rpm @ 11.1V |
| medium | [robogami_config_medium.yaml](../etc/robogami_config_medium.yaml) | 57.2g | 1.4 Nm @ 11.1V | 57 rpm @ 11.1V |
| big | [robogami_config_big.yaml](../etc/robogami_config_big.yaml) | 65g | 1.9 Nm @ 12.0V | 70 rpm @ 12.0V |

All values are from each motor's datasheet, not a
physical measurement, and are applied at each motor's own recommended input voltage. The
small/medium/big naming is ordered by both mass and stall torque consistently.

`motor_torque_limit` and `motor_speed_limit` become the `l1`/`l2`/`l3` joints' `effort`/`velocity`
limits (see [How the speed limits were set](#how-the-speed-limits-were-set)). `motor_mass`/`motor_width`/`motor_height`/`motor_depth` are used to build each motor as
its own box-shaped link (`motor1`/`motor2`/`motor3`, visual + inertial, no collision/convex-hull
geometry yet) fixed to the `base` plate near its leg's attachment point, instead of
`generate_robot_description.py`'s point-mass-only representation -- the box's mass is back-solved
to match `motor_mass` exactly. The motors mount on their side, confirmed against a measured photo
of the real mounting: `motor_height` is the LONGEST dimension and runs radially (outward from the
hexagon center, toward its edge), `motor_depth` runs tangentially (flat along the mounting
bracket), and `motor_width` -- not `motor_height`, despite the name -- is what stands vertically
above the plate.

Each motor box is pulled in from the raw hexagon-edge attachment point by half its own length, so
it doesn't overhang the plate, then shifted radially by `motor_shift`: toward the hexagon center
when positive, outward when negative. The values put both hinge axes, the leg's bottom one
(the motor shaft) and its top one, the same distance inside their plate's edge: 12mm for "small"
(`motor_shift` 2.6mm), 5mm for "medium"/"big" (`motor_shift` -7mm: their motor box overhangs the
plate edge by 7mm). `top_leg_attachment_inward_shift` sets how far inside the top hexagon's edges
the legs attach to it (the top hinge axis: "small" 12mm, "medium"/"big" 5mm).

Each leg (`l1`/`l2`/`l3`) attaches at its motor's actual output-shaft rotation axis, not at the
raw hexagon-edge point used to place the motor box itself: `leg_rotation_axis_inward_shift` and
`leg_rotation_axis_downward_shift`, both measured from a photo of the real mount, from the
motor's outer edge (farthest point from the hexagon center) and the motor box's own top face
respectively. Per-variant since bigger motors attach to the base differently -- "small" is
9.4mm/9.75mm, "medium"/"big" are 12mm/15mm.

### How the speed limits were set

`motor_speed_limit` is NOT the datasheet no-load speed (which a motor only reaches with zero
torque), and `unactuated_joint_speed_limit` is derived from it. Both come from a static analysis
of the closed chain on the generated URDFs: for leg angles from 10&deg; to 70&deg;, the motors'
holding torque is computed by virtual work (gravity projected through the loop-closure
constraints of legs 2/3 onto the top hexagon), with 0, 0.2 and 0.5kg payload at the top center.

Holding torque per motor in stance (top hexagon at 93mm) -- it is highest with flat legs and
drops as they rise:

| Variant | Robot alone | +0.2kg | +0.5kg | Speed at +0.5kg |
| --- | --- | --- | --- | --- |
| small | 0.011 Nm (1.2% stall) | 0.062 Nm (6.7%) | 0.137 Nm (15%) | 5.8 rad/s |
| medium | 0.012 Nm (0.8%) | 0.067 Nm (4.8%) | 0.150 Nm (11%) | 5.3 rad/s |
| big | 0.012 Nm (0.6%) | 0.067 Nm (3.5%) | 0.150 Nm (8%) | 6.8 rad/s |

"Speed at +0.5kg" uses the linear torque-speed approximation `no_load_speed * (1 - torque /
stall_torque)`; 0.5kg is roughly what the big module carries when stacked under medium + small.
`motor_speed_limit` is ~60% of that loaded speed, as a margin for supply voltage sag, heating and
tracking error:

| Variant | `motor_speed_limit` | `unactuated_joint_speed_limit` |
| --- | --- | --- |
| small | 3.5 rad/s | 7 rad/s |
| medium | 3.2 rad/s | 6.5 rad/s |
| big | 4.0 rad/s | 8 rad/s |

Set the same velocity limit in each motor's firmware, so the hardware enforces what the controller
plans with.

The passive joints are driven by the motors through the closed chain: from the closure Jacobian,
the spherical joints' `x_l*roty` turn up to ~2x faster than the motors (1.4-2.0x, growing with
the leg angle), `l1topBase`/`l*TopMove` 0.4-1.0x. `unactuated_joint_speed_limit` is therefore
2x `motor_speed_limit` -- a lower value (it used to be 1 rad/s) silently caps the motors instead,
since the QP has to respect both.

Not modeled: hinge friction/stiffness (could dominate these small gravity torques), off-center
loads, and supply voltage below the motor's recommended one. Validate on hardware by logging
Present Velocity during fast moves under load, and lower the limit if the motor can't keep up.
