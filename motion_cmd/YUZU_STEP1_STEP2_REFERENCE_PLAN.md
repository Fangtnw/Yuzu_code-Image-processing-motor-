# Yuzu Steps 1 and 2: Motor 1 camera reference

Updated 2026-11-03. Motor numbers retain the current GUI machine roles and
backend wiring in [AXIS_WIRING.md](AXIS_WIRING.md). The motor-control team
subscribes to the detector on the separate camera PC. No motor controller
launch or automatic motion is required to preview the target.

## Step 1: detect at home and pierce

Motor 1 stands by at its measured home encoder position. The camera detects
the red 0° top point and publishes `/yuzu/y_offset_mm` as
`std_msgs/msg/Float32`; see [MOTOR1_VISION_HANDOFF.md](MOTOR1_VISION_HANDOFF.md)
for its sign and inset. The operator measured encoder position **204 mm**
when the holder tip reference reaches the camera frame-center plane. This is
the `q_frame_mm` reference used for the absolute Motor 1 target.

Motor 1 increases downward. With the detector's signed offset, the target is:

```text
q_insert_mm = q_frame_mm - y_offset_mm
              + (pierce_depth_mm - detector_inset_mm) + allowance_mm
```

The current detector red point is 3 mm inside the original yuzu contour.
Default pierce depth is 3 mm and extra allowance is 0 mm, so neither 3 mm is
added twice. A negative detector offset increases the target and moves Motor 1
farther downward. With default depths and zero allowance, the target is
`204 - y_offset_mm`, or `204 + camera_depth_mm` when
`camera_depth_mm = -y_offset_mm`. The former `260 - 5 - vertical_height - 3` floor-reference
calculation is historical and is not used for this camera-based Step 1.

Preview using one newly published detector value:

```bash
ros2 run motor_controller yuzu_motor1_reference --offset-from-detector
```

Or preview a signed manual offset with `--y-offset-mm VALUE`. The script
prints the input and both Step 1/2 targets without commanding hardware.
Only after checking the calibration and a clear path, add `--step insert
--execute`. The CLI requires fresh Motor 1 position and Operation Enabled
status, a current position within 0.1 mm of the specified home pose, and a
guarded target inside the default 0..250 mm range. If the GUI has applied a
different Motor 1 maximum, pass the same value with `--max-position-mm`.
Confirm movement from feedback.

## Step 2: lift

In the GUI, Step 2 defaults to **Lift by distance**. The default is 155 mm, so
`q_lift_mm = q_insert_mm - 155 mm`. Select **Lift to encoder position** to command
a fixed Motor 1 encoder reading instead (for example, 155 mm). The selected
target must be above insertion and must not pass home. For distance mode, the distance must be positive
and move at least one encoder count. The calculated target must satisfy
`home_encoder_mm <= q_lift_mm < q_insert_mm`.
The CLI requires Motor 1 feedback at the calculated insertion target before
it sends a lift. Reuse the same captured detector offset and calibration
values for Steps 1 and 2; a fresh measurement from another fruit must not
change the insertion target between those steps.

## Remaining calibration and integration

- Recheck the 204 mm frame-center encoder reference, the exact home encoder
  position, and the physical holder tip reference after mechanical changes.
  Confirm the camera scale at the installed pose.
- Verify the 3 mm detector contour inset and the desired physical piercing
  depth at the installed hardware. Extra allowance defaults to zero.
- Associate a detector offset with the current fruit. The current `Float32`
  message has no fruit ID or capture timestamp.
- Maintain the camera-acquisition timing and subsequent contour processing
  handoff separately. Motor 3/4 depth and Motor 5 orbit planning are recorded
  in their own documents.

The earlier 260 mm holder-to-conveyor-floor observation and approximately
5 mm fruit-bottom gap remain historical measurements; they do not define the
new camera-based Motor 1 target.

## Live Step 1 check (2026-11-03)

With the manually launched GUI, both EtherCAT slaves were OP, Motor 1 was
Operation Enabled at about 0.006 mm home, and the active guard reported
0.450 m/s² symmetric acceleration/deceleration. A fresh detector value of
`-30.0 mm` produced a guarded Step 1 target of `234.0000 mm`. Motor 1 feedback
settled at `234.0024 mm`. The first script attempt sent no target because its
ROS publisher checked for a subscriber before discovery completed; the CLI
now waits up to five seconds for that subscriber. The retry reached the
target. No Step 2 lift was commanded. For a later lift, reuse the captured
`--y-offset-mm -30` rather than reading a new camera offset after Motor 1 has
moved. In that historical test, the operator requested a 150.00 mm upward
travel. With both EtherCAT slaves OP and Motor 1 Operation
Enabled, the script commanded `84.0000 mm` using that same captured offset.
Feedback settled at `84.0048 mm`. The current default is a 155 mm lift
distance. This completed the historical Step 1/2 motion demo;
the measured positions do not by themselves establish physical piercing
depth or fruit handling quality.

The repeatable operator command is documented in
[MOTOR1_VISION_HANDOFF.md](MOTOR1_VISION_HANDOFF.md): preview with
`bash scripts/run_motor1_step1_step2_demo.sh`, then launch the manually
supervised sequence with `bash scripts/run_motor1_step1_step2_demo.sh --execute`
after Motor 1 is back at home and the detector is publishing for the next
fruit. It captures one offset for both moves and leaves Motor 1 lifted.
