# Yuzu peeler motor control: code review

This folder contains the source used by `ros2 launch motor_controller yuzu_peeler.launch.py`. Start with `motion_cmd/launch/yuzu_peeler.launch.py`, then read `motion_cmd/motor_controller/yuzu_peeler_gui.py` for the operator controls and sequence.

## Current motor mapping

| Motor | Function | EtherCAT slave / local axis | Guard module |
| --- | --- | --- | --- |
| 1 | Vertical pickup slide | 0 / 1 | `motor1_vertical_slide_guard.py` |
| 2 | Yuzu rotation | 0 / 2 | `motor2_yuzu_rotation_guard.py` |
| 3 | Peeler feed slide | 1 / 2 | `motor3_feed_slide_guard.py` |
| 4 | Peeling depth slide | 2 / 1 | `motor4_peeling_slide_guard.py` |
| 5 | Peeler orbit | 1 / 3 | `motor5_peeler_orbit_guard.py` |
| 6 | Conveyor | 0 / 3 | `motor6_conveyor_guard.py` |
| 7 | Pickup transfer slide | 1 / 1 | `motor7_transfer_slide_guard.py` |

The mapping is implemented in `motion_cmd/config/` and `motion_cmd/urdf/`. Motor numbers identify machine functions and remain stable when cables change. The ROS 2 package registration files are `motion_cmd/package.xml`, `setup.py`, `setup.cfg`, and `resource/motor_controller`.

## Motion flow

The GUI publishes guarded `/yuzu/motorN/...` commands. Each motor guard checks its limits and feedback before sending commands to `ros2_control`. `conveyor_index.py` handles Motor 6 indexed moves. `yuzu_motor1_reference.py` plans pickup from either a fixed encoder target (the default) or the camera Y offset; `yuzu_motor1_reference_cli.py` executes its GUI request. `yuzu_absolute_move_cli.py` executes the operator-entered Motor 7 transfer and Motor 1 drop targets. `yuzu_contour_feed.py`, `yuzu_motor5_orbit_plan.py`, and `peeling_contour_plan.py` calculate the peel path; `peeling_contour_executor.py` runs it. The GUI receives camera measurements from an external computer.

The included `patches/ethercat-driver-multiaxis.patch` extends the pinned EtherCAT driver from `azd3a_ws.repos` for the two three-axis drives. The upstream driver retains its Apache-2.0 license; the application license is in `LICENSE`.

For layout inspection without connected hardware, launch with `gui_only:=true`. The operation sequence requires measured Motor 7 peeling, retreat, and drop positions plus a Motor 1 drop standby position in the GUI. No transfer targets are supplied by default.
