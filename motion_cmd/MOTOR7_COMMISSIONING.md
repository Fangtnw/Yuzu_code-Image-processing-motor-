# Motor 7 first-motion commissioning

This path is separate from the integrated seven-motor GUI. It maps EtherCAT
slave 1, local Axis 1 to Motor 7 and keeps slaves 0 and 2 passive. Slave 2 is
the single-axis `AZD-KED` (product `0x13E5`); it is not configured as an
`AZD3A-KED`. The full mapping is in [`AXIS_WIRING.md`](AXIS_WIRING.md).

## Evidence and provisional scale

- Motor 7 actuator: `EZSM4LD040AZAK`, 12 mm ball-screw lead, 400 mm nominal
  stroke; motor `AZM46AK` (label photo and Oriental Motor sources in
  [`AZD3A_HARDWARE.md`](AZD3A_HARDWARE.md)).
- Slave 1 local Axis 1 reported electronic gear A=1, B=1.
- Read-only PREOP feedback: `0x6041=0x1237`, `0x6064=-162396` counts,
  `0x603F=0x0000` (no drive error).
- Provisional conversion: `10,000 / 12 = 833.333333` counts/mm, or
  `0.0012 mm/count`; raw `-162396` corresponds to `-194.8752 mm` in the
  current drive coordinate. This is **not** a machine zero.

The isolated guard accepts only startup-relative offsets within ±0.5 mm at
1 mm/s and 5 mm/s². It also requires fresh feedback within 5 mm of the
recorded raw starting position before accepting a command. No full-stroke
limit or positive machine direction has been established.

## First-motion procedure

1. Verify Motor 7 is physically on slave 1 local Axis 1, Motor 4 is on slave 2,
   the carriage is clear for at least 0.5 mm in each direction, and the
   moving Motor 1/Motor 2 assembly and its cables have clearance. Keep the
   integrated GUI and other motor launches stopped.
2. Build and source the package from `~/kyutech/azd3a_ws`:

   ```bash
   cd ~/kyutech/azd3a_ws
   colcon build --packages-select motor_controller
   source /opt/ros/humble/setup.bash
   source install/setup.bash
   ```

3. Launch the isolated commissioning backend:

   ```bash
   ros2 launch motor_controller motor7_commissioning.launch.py
   ```

4. Confirm the controller and feedback are live before a command:

   ```bash
   ros2 control list_controllers
   ros2 topic echo /joint_states --once
   ```

5. From another sourced terminal, request a **+0.100 mm** relative move:

   ```bash
   ros2 topic pub --once /motor7_commissioning/offset_mm std_msgs/msg/Float64 '{data: 0.1}'
   ```

   Check the physical direction and feedback. To return to the saved start,
   publish `{data: 0.0}` to the same topic. Do not use the integrated GUI or
   a full-stroke command until scaling, direction, mechanical clearance, and
   the new seven-motor backend are verified.

The package was built into `~/kyutech/azd3a_ws/install` and the launch file
was parsed offline on 2026-12-07. The first live `+0.100 mm` command changed
Motor 7 feedback from `-0.1909464 m` to `-0.1908480 m`: `+0.0984 mm`, or
82 encoder counts. This confirms the commanded positive count direction and
the provisional scale over this small move; the operator could not visually
resolve the travel. A subsequent `+0.500 mm` test command visibly moved the
carriage toward the **conveyor**; commanding the startup-relative `0.0 mm`
target moved it back toward the **peeler**. Therefore the present commissioning
raw sign is positive toward the conveyor. The intended machine convention is
Motor 7 positive toward the peeler, so the integrated command/feedback mapping
must reverse the sign; do not infer machine direction from this test topic.

The operator reported that Motor 1 was at its lowest position during this
test. Before any long Motor 7 transfer, Motor 1 must return to its **0 mm home
encoder position**. Treat that as the provisional interlock condition until
the operator provides a measured clearance threshold and tolerance. The
The isolated commissioning guard stays at ±0.5 mm. The operator subsequently
confirmed the absolute encoder reads about 190 mm halfway along the slide
and 0 mm at its home near the conveyor. The integrated manual guard therefore
uses absolute 0..400 mm targets. A move requires fresh
Motor 1 feedback within the adjustable clearance range (default 0..150 mm)
and stops if that condition is lost. The integrated full sequence remains disabled pending transfer-step
validation on the assembled mechanism.
The live starting position differed from the earlier
PREOP SDO snapshot by about 3.93 mm, so that snapshot must not be treated as
the machine zero. The operator confirmed that a simultaneous Motor 1 encoder
change was due to a separate intentional command. Machine direction and
usable travel limits remain pending.

The integrated GUI has a Motor 7 manual panel in the upper row. Its machine
sign is reversed from the isolated commissioning topic: positive moves toward
the peeler. It shows the absolute encoder coordinate, accepts a 0..400 mm
target, and provides speed, step, and return-home controls. Its default
450 mm/s speed and 225 mm/s² acceleration/deceleration match Motor 1; the
speed cap is adjustable up to 600 mm/s while stopped. The GUI has a Motor 1
clearance maximum box for Motor 7; the backend applies 0..150 mm by default,
and accepts an upper limit from 0 to 400 mm. Do not run this
isolated launch and the integrated launch at the same time.
