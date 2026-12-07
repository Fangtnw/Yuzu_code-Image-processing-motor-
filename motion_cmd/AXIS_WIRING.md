# Physical axis wiring for the integrated launch

The seven-motor mapping is in the table below. The `/yuzu/motorN` names
identify machine **roles**, not controller ports. Physical Axes 1–3 belong
to EtherCAT slave 0, Axes 4–6 to slave 1, and Axis 7 to the single-axis
slave 2. Each AZD3A-KED has three local axes with CiA-402 object offsets
0x0000, 0x0800, and 0x1000; the AZD-KED has one local axis.

**Operator naming rule:** Continue calling motors by the numbers shown in the
current GUI and operation sequence. Motor 1 is always vertical placement,
Motor 2 yuzu spin, Motor 3 gripping/feed slide, Motor 4 peeling-depth slide,
Motor 5 rotary peeler index, Motor 6 conveyor, and Motor 7 horizontal
pickup-to-peeler transfer. A GUI button labelled
“Motor 3” still means the gripping/feed slide even though its cable is now on
physical Axis 5. Only the backend mapping from a logical motor to an EtherCAT
slave and local axis changes when wiring moves. Do not renumber GUI steps or
public `/yuzu/motorN` topics to match connector numbers.

The integrated launch is `yuzu_peeler.launch.py`. Its physical PDO mapping is
in `config/azd3a_motor1_motor2_slave.yaml` (slave 0) and
`config/azd3a_motor4_motor6_slave.yaml` (slave 1), plus
`config/azd_ked_motor4_slave.yaml` (slave 2). The xacro
`urdf/azd3a_motor1_motor2.urdf.xacro` declares the matching command/state
interfaces and CiA-402 modes. `config/azd3a_motor1_motor2_controllers.yaml`
assigns each logical controller to a composite joint. The guards and GUI
select their feedback by joint and interface name. The separately named
commissioning launch files retain their historical wiring and must not be
used as proof of the current integrated port assignment.

## When the harness changes again

1. Record each physical port's **motor model, machine role, drive electronic
   gear settings, direction, and EtherCAT slave position/alias** in the table.
   Verify these on the actual drives. Do not move an old scaling factor to a
   different motor merely because it now occupies that port.
2. Change the affected integrated slave YAML files: the local-axis PDO indices and
   object indices must follow the *port*; the command/state interface names,
   scaling, and status names must follow the *motor role*. Keep one command and
   one feedback source for each motor.
3. Change the integrated xacro's interface declarations and secondary/tertiary
   mode and object offsets, then the controller YAML's joint assignments.
   Update each guard's feedback joint and interface names, the integrated
   launch parameters, and the GUI's joint/interface lookup.
4. Run the offline suite, expand the xacro, and inspect every command/state
   interface using `ros2 control list_hardware_interfaces`. With power safely
   controlled, verify feedback identity and direction for each port before
   enabling a motion command. Recheck limits and startup behavior after a
   motor model or electronic gear change.

The old commissioning records in `AZD3A_HARDWARE.md` remain historical
measurements; they do not establish the new harness's live electrical or
mechanical behavior.

## Seven-motor harness and integrated software mapping (2026-12-07)

Motor 7 is the horizontal linear slider carrying the Motor 1/Motor 2 pickup
assembly between the conveyor and peeling mechanism, then back for release.
The operator reports that cable reach requires Motor 7 to take physical Axis 4
(controller 2 / EtherCAT slave position 1, local axis 1). Motor 4 moves to
controller 3 / EtherCAT slave position 2, its single local axis (physical
Axis 7). The existing GUI and `/yuzu/motorN` role numbers remain unchanged.
On 2026-12-07 the operator's `ethercat slaves` output showed slaves 0 and 1 as
`AZD3A-KED rev0301` and slave 2 as **`AZD-KED rev0001`**; all three were in
PREOP. This confirms the observed chain position and controller model, but
does not verify which motor is physically attached to each port.
The full slave-2 identity is vendor `0x000002BE`, product `0x000013E5`,
revision `0x00000001`; it advertises CoE, FoE, PDO assignment/configuration,
and distributed clocks. Its EtherCAT identity is different from the first
two controllers (`0x000013AF`, revision `0x01110301`).

| Physical axis | Observed slave position | Local axis | Logical motor | Machine role |
|---|---:|---:|---:|---|
| 1 | 0 | 1 | 1 | Vertical placement |
| 2 | 0 | 2 | 2 | Yuzu spin |
| 3 | 0 | 3 | 6 | Conveyor |
| 4 | 1 | 1 | 7 | Horizontal pickup/peeling transfer slider |
| 5 | 1 | 2 | 3 | Gripping/feed linear slide |
| 6 | 1 | 3 | 5 | Rotary peeler index |
| 7 | 2 | 1 (only axis) | 4 | Peeling-depth slide |

The integrated xacro, PDO configurations, controller YAML, guards, and manual
GUI now implement this seven-motor map. Motor 7 uses its absolute 0..400 mm
encoder coordinate, 0 mm at home near the conveyor, positive toward the peeler.
Manual speed and acceleration default to Motor 1's 450 mm/s and 225 mm/s².
Motor 7 moves require Motor 1 in the adjustable clearance range,
default 0..150 mm. The new three-slave integrated launch has
**not** been physically validated yet. Keep the separate commissioning
history distinct from this integrated mapping.

Photos of the new assembly show an Oriental Motor AZM46AK stepper motor and
an EZSM4LD040AZAK linear slide. The exact-model catalog specifications and
source links are recorded in [`AZD3A_HARDWARE.md`](AZD3A_HARDWARE.md). Those
specifications do not establish the installed drive's electronic gearing,
mm-per-count scaling, home direction, usable travel limits, or safe
speed/acceleration. Live slave 2 identity and both new port gear ratios have
been read; physical Motor 4 attachment and its direction on slave 2 remain
to be verified. The AZD-KED has its own configuration with product `0x13E5`.
