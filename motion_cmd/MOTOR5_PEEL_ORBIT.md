# Motor 3/4 contour feed and Motor 5 peeling orbit

Motor numbers keep the current GUI roles. Motor 5 is the rotary peeler index
on physical Axis 6. A live 5° direction test established that a **positive**
signed Motor 5 target rotates physically **clockwise**. At Motor 5's runtime
zero, the peeler is at the side-of-yuzu origin pose.

## Default side-start sequence

1. With Motors 3/4 at 0 mm, verify Motor 5 is at its **0° origin**. The setup
   step sends no Motor 5 movement command.
2. At 0°, Motor 3 is the lower blade on the right, with primary camera ray
   **90°**. Motor 4 is the upper blade on the left, with primary ray **270°**.
   Feed both slides to their calculated starting targets. The independent
   top/bottom offsets peak later at Motor 5 -90°, where Motor 3 averages
   180°/0° and Motor 4 averages 0°/180°. Each offset ramps in and out over
   the selected angle on either side (5° by default). A 0° fade setting
   applies the offset only at the -90° sample.
3. Sweep Motor 5 **100° counterclockwise**, 0°, -5°, ... -95°, -100°.
   Precompute Motors 3 and 4 targets from the 5° contour rays, then update
   both slides from the measured Motor 5 angle during the continuous sweep.
4. At **-100°**, keep both slides at their final feed targets and move Motor 5
   **10° clockwise** to **-90°**. Confirm return
   from feedback.
5. At **-90°**, retract both slides to **0 mm** to release the yuzu. Confirm
   retraction from feedback.
6. Return Motor 5 to its **0° origin** with both slides retracted at **20 rpm
   (120°/s)**. Only this final return uses the 20 rpm setting; the contour
   sweep and -100° to -90° move use the selected sweep speed.

`motor_controller/yuzu_motor5_orbit_plan.py` generates this order without
publishing motor commands. The previous +90° to -10° to 0° orbit was tested
with the slides retracted. The reversed orbit has not yet been verified on hardware.

## Selectable top-start sequence

Choose **Top start (−90°)** in the Operation sequence tab. The setup step
moves Motor 5 from its 0° side origin to −90° while Motors 3/4 stay at 0 mm.
The peel step requires that −90° start, grips using the top/bottom 0°/180°
camera ray pairs, then sweeps clockwise through −85°, −80°, ... +10°.
The top/bottom offset is applied at the initial −90° grip and fades out over
the selected angle; the Motor 5 fade speed applies at the start of this sweep.
At +10°, Motor 5 returns to 0° while the slides hold their final feed targets.
The slides then retract at 0°. The final origin check sends no additional
Motor 5 movement command. **Side start (0°)** remains the default.

## Camera points and slide targets

`image_proc/yuzu_detection_curve_centdist4.py` now publishes
`/yuzu/contour_point_offsets` as `std_msgs/msg/Float32MultiArray`: 216 values,
72 measured triples `[angle_deg, dx_mm, dy_mm]` for 0°, 5°, ..., 355°. Coordinates
are relative to the yuzu centroid; X points right, Y points up, angles
increase clockwise from the top. The points are on the contour already
shifted 3 mm inward. The existing 11-point `/yuzu/yellow_dot_offsets` and
`/yuzu/y_offset_mm` topics remain unchanged. The new publisher must be
deployed and restarted on the vision PC before it appears in the motor PC's
ROS graph.

At slide encoder **0 mm**, each blade reference is **35 mm** from the yuzu
center. The yuzu rotates about itself during peeling. The operator selected a
**mirror pair** of contour rays for each blade at each Motor 5 step. For
example, Motor 3 averages 30° with 330°; Motor 4 averages 210° with 150°.
For each blade:

```text
radius_a_mm     = hypot(dx_a_mm, dy_a_mm)
radius_b_mm     = hypot(dx_b_mm, dy_b_mm)
mean_inset_radius_mm = (radius_a_mm + radius_b_mm) / 2
outer_radius_mm = mean_inset_radius_mm + source_inset_mm
slide_target_mm = 35 mm - outer_radius_mm + peel_depth_mm
```

The operator selected the **outer fruit surface** with **0 mm blade
penetration** for the current preview. `source_inset_mm` defaults to 3 mm
because the camera publishes an inward-shifted contour; `peel_depth_mm`
defaults to 0 mm. Restore that inset once to estimate the original outer
radius. `motor_controller/yuzu_contour_feed.py`
validates all 72 measured rays, selects the camera's matching 5° points at
each Motor 5 waypoint, averages each blade's mirror rays,
rounds slide targets to their
0.0001 mm count, and rejects targets outside the 0..30 mm guarded stroke.
It does not command motors. The 35 mm distance is a first calibration value;
the two blades can receive separate measured values later.

A live 5° camera sample previously gave Motor 4 a mean inset radius near
13.9 mm at the former Motor 5 +90° starting angle. Using the inset directly produced a 21.1 mm slide
target outside the previous 20 mm software limit. Restoring the 3 mm source inset gives an
estimated 18.1 mm outer-surface target. The correction is an approximation
because the detector shifts contour vertices toward the centroid before
casting rays; confirm blade contact against the actual fruit and adjust the
camera or blade calibration if needed. The preview continues to reject any
calculated target outside the guarded stroke.

On 2026-11-03, a fresh 72-point live sample passed the corrected no-motion
preview at all 21 sweep waypoints. The printed Motor 3 targets ranged about
14.18..15.89 mm and Motor 4 targets about 12.78..17.85 mm. These are one
fruit's estimated outer-surface positions, not a powered blade-contact test.

At Motor 5 0°, Motor 3's primary ray is 90° and Motor 4's is 270°. During the
counterclockwise sweep, Motor 3's primary ray follows **90° to 190°** along
the lower side and its mirror ray follows **90° to 350°**. Motor 4's primary
ray follows **270° to 10°** along the upper side and its mirror ray follows
**270° to 170°**. The calculated slide
targets are used by the guarded Step 3 coordinator after a complete contour
and motor start state have been checked.

The full contour topic now measures every 5°; the legacy yellow and diameter
topics still use 30° points. No radius interpolation is used for 5° feed
targets. Before powered contour peeling, compare the preview with the
installed geometry and blade direction. A complete profile must be captured for the
fruit being peeled; the current array has no fruit ID or capture timestamp.

After the vision PC runs the updated `centdist4.py`, inspect one profile on
the motor PC with:

```bash
ros2 topic list -t --no-daemon | grep /yuzu/contour_point_offsets
ros2 run motor_controller yuzu_contour_feed_preview
```

The preview prints 21 rows: the 0° starting feed and each 5° sweep target
through -100°. It sends no commands. It validates every slide target against
0..30 mm before printing the table. After the sweep, Motor 5 returns to -90°
with the slides held; the slides then retract before Motor 5 returns to 0°.

## Historical Motor 5-only orbit check (2026-11-03)

With both slides retracted to 0 mm, the operator placed Motor 5 at its side
origin, captured runtime zero, and confirmed a clear path. Both EtherCAT
slaves were OP and Motor 5 was Operation Enabled. Guarded absolute targets
`+90°`, `-10°`, and `0°` were sent one at a time. Encoder feedback moved from
`-18.07094359827306` rad at origin to `-16.500147271478166` rad at +90°,
then `-18.24549048610651` rad at about -10°, and returned to the exact
origin reading. Motors 3/4 remained at 0 mm. This verifies the Motor 5 path
only; no contour feed or blade contact was commanded.

## Coordinated Step 3 command

Run `ros2 run motor_controller peeling_contour_executor` to print and validate the
25-action plan without moving motors. Run
`ros2 run motor_controller peeling_contour_executor --execute` only after checking
blade clearance and the intended fruit. The command freezes one 72-ray
contour, validates all 21 feed targets before motion, requires fresh enabled
feedback for Motors 3/4/5, both slides at 0 mm, Motor 5 at its operator-set
runtime zero, and all three guarded command subscribers. The setup phase
checks the zero pose without moving Motor 5. It applies the initial grip
offsets at 0°, then commands one continuous Motor 5 sweep to -100°.
The initial grip starts the sweep as soon as both slide targets are reached,
unless `--initial-grip-hold-s` requests a 0..30 second hold (default 0).
The Motor 5 speed command is prepared before the grip command.
During the sweep it interpolates the prevalidated 5° slide targets
from measured Motor 5 angle and updates both slides at 20 Hz. The Motor 5
guard limits sweep speed to 10°/s by default; `--sweep-speed-deg-s` accepts
1..180°/s. `--fade-sweep-speed-deg-s` separately sets the speed around the
top/bottom offset at -90° (default 5°/s, maximum the normal sweep speed).
The speed reduction begins before the fade ramp to allow for command delivery;
normal speed resumes after the ramp, or before return to release when the
ramp extends to -100°. The sequence stops if either slide trails its contour target
by more than the configured peel lag limit (default 5 mm, adjustable 0.1..10 mm
in the Operation sequence tab). At -100° it returns Motor 5 to -90° with the slides holding
their final feed targets, retracts both slides, then returns Motor 5 to 0° at
20 rpm (120°/s).
Setup, return, and release
still wait for measured settling. A stale
status or timeout stops the sequence
at the last commanded targets; the operator must inspect the machine before
recovering. The contour is frozen for one run and the camera topic has no
fruit identifier or timestamp, so check that its preview matches the fruit
being peeled.

The updated Motor 5 guard must be restarted before using `--execute`;
the sequence requires its guarded speed-limit subscriber.

In the GUI Operation sequence, the 0° peeler setup check is a separate step. The
coordinator can run the same split from a terminal: `--phase setup --execute`
checks Motor 5 at runtime zero without moving it and needs no contour;
`--phase peel --execute` requires Motor 5 already at 0° and both slides at
0 mm. The default `--phase all` retains the combined behavior. Signed
`--motor3-offset-mm` and `--motor4-offset-mm` corrections shift the computed
feed targets inward when positive. The independent
`--motor3-initial-grip-offset-mm` and `--motor4-initial-grip-offset-mm`
values are added to the initial grip targets at 0°. The
`--initial-grip-fade-deg` setting controls how many degrees they take to fade
to zero (5° by default; 0° holds them throughout the sweep). Every corrected target is validated
against the 0..30 mm slide limits before motion.
