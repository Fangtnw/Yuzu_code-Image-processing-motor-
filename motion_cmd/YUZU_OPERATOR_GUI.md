> Current integrated physical port wiring: [AXIS_WIRING.md](AXIS_WIRING.md). Motor numbers in this document identify machine roles.

# Yuzu Peeler Operator GUI

## Current operation order

1. Index Motor 6 conveyor and capture the camera Y offset and contour.
2. Motor 1 pierces using the selected pickup mode, then lifts using the
   selected lift mode.
3. Motor 7 transfers the yuzu to the peeling area encoder target.
4. Motor 2 rotates the yuzu; Motors 3–5 set up and peel using the saved contour.
5. Motor 7 retreats to its partial retreat encoder target.
6. Motor 1 lowers to the drop standby encoder target.
7. Motor 7 moves to the drop area encoder target.
8. Motor 1 returns home to release the yuzu.

The three Motor 7 targets and Motor 1 drop standby target start blank. Enter
measured absolute encoder positions in the Operation sequence tab before
running those steps. Motor 7 targets must decrease from peeling area to
partial retreat to drop area. Motor 1 must stay within Motor 7's applied
clearance range during each transfer; the full sequence checks the drop
standby target against that range before starting.

Motor 1 pickup defaults to **Fixed encoder target**, with 234 mm entered as
the initial target. This target is aligned to Motor 1's encoder count before
commanding. Select **Camera offset** to calculate insertion from the saved
camera Y offset, frame position, and placement corrections. The lift step
uses the pickup target actually commanded by the placement step. Fixed pickup
can run by itself without a camera snapshot; contour peeling still needs a
captured camera contour or fixed demo contour.

The operator panel controls guarded public interfaces for all seven machine
motors across two AZD3A controllers and one single-axis AZD-KED. It never publishes directly to
raw ros2_control topics. It shows per-axis ROS feedback freshness and guard
topic connections and drive statuswords. Motion readiness requires fresh
feedback and all seven drives in Operation Enabled. This software indication
is not an independent safety interlock or a substitute for a hardware stop.
The external GUI topic names, message types, units, and conveyor request
protocol are specified in `MOTOR_ROS2_INTERFACE.md`.

## Safety boundary

- The on-screen rotary stop sends controlled zero-speed commands to Motors 2
  and 6. It is not an emergency stop; keep the physical power cutoff
  accessible.
- Motor 1 defaults to 0..250 mm from top home, with larger encoder values
  moving downward. The GUI **Max down (mm)** field can request a different
  guarded maximum within the 400 mm actuator envelope; the **Applied** value
  comes from the Motor 1 guard. The edited limit is runtime-only and resets
  to 250 mm on backend restart. The Manual control **Speed cap (mm/s)** field
  applies a guarded speed greater than 0 and at most 600 mm/s while Motor 1 is stopped;
  the **Applied** value confirms acceptance. It defaults to 450 mm/s after a
  backend restart and affects manual and sequence moves. Its 225 mm/s²
  acceleration/deceleration ramps reach or stop from that cap in about 2 s on a long
  enough move. The catalog page does not give a maximum acceleration rating.
  The operator has validated 100 mm/s physically, so the cap and new ramp need
  staged validation on the loaded assembly. A rest-to-rest move at the full
  450 mm/s cap needs about 900 mm to accelerate and brake, so it cannot reach
  that cap and stop within the default 250 mm range.
- Motor 1 now uses a provisional top home: 0 mm is raw encoder count 2,001,
  and positive targets move downward. This direction and the assembled travel
  need a small supervised physical validation before full-range operation.
- Motor 2 is capped at 416 rpm, its published output maximum. The editable
  speed field defaults to 250 rpm; enter 416 rpm for the rated maximum.
  The default acceleration/deceleration is 832 rpm/s, reaching the cap in
  0.5 s. Acc/dec entries remain adjustable, but guards reject values too low
  for the requested speed or above the configured ceiling; these are software
  ramps, not manufacturer ratings.
- Motors 3 and 4 are guarded to 0..30 mm (the DR28 catalog stroke is 30 mm) in
  0.0001 mm hardware-count steps. Both have an adjustable 0.1..40 mm/s speed
  cap in the Manual control and Operation sequence tabs (default 40 mm/s).
  They use symmetric 200 mm/s² acceleration/deceleration ramps, reaching
  40 mm/s in 0.2 s on a sufficiently long move.
  The acceleration equals the DR28's published 200 mm/s² maximum. Motor 3 uses
  the custom `motor3_position` interface on slave 1 local Axis 2
  (physical Axis 5).
- Motor 6 indexes 140 mm per step and is limited to 60 output rpm, about
  133.83 mm/s at the calibrated conversion. The GUI requests 100.0 mm/s by
  default with a 120 rpm/s software
  ramp; the configured speed is reached within 0.5 s;
  acc/dec entries are constrained to satisfy that time.
  The 0.5-second watchdog remains, refreshed by index heartbeats during a
  step or speed commands during manual running. Backend indexing requires
  position, velocity and enabled status together, no older than 0.1 s. Positive RPM
  is the physically verified forward conveyor direction.
- Motor 5 defaults to -180°..+45° from an operator-defined runtime
  origin. The manual speed defaults to 20 rpm and is adjustable from 1 to
  150 rpm in the Manual control tab; 150 rpm is its published output maximum.
  The guard also starts at 20 rpm after launch. Its 300 rpm/s ramp is a
  software profile, reaching 150 rpm in 0.5 s when the move is long
  enough. The encoder/drive has no intrinsic angular travel stop, so
  the mechanical fixture must define any wider safe range. Before zero capture, the `<`/`>`
  step buttons provide guarded manual jogging; stop the mechanism, then press
  **Set current position as zero** before using typed angle or return commands.
  The GUI **Min CCW (deg)** field can request a different guard minimum
  between -180° and 0°; confirm the guard's **Applied** value before moving.
  The edited limit resets to -180° on backend restart.
  The -180° limit applies after runtime zero is captured. Before zero capture,
  manual jogging has no runtime-relative reference, so check clearance directly.
  After zero capture, `<` increases and `>` decreases the signed target through zero within
  the applied range. Enter a positive angle for CW or a negative angle for CCW;
  Motor 5 has no separate direction buttons. The buttons step from fresh
  measured encoder angle relative to the runtime zero, then update the displayed
  target. Before zero capture, manual jog steps also start from measured position.
  A step is rejected when position feedback is missing or stale.
- Motor 7 has an upper-row manual panel using the absolute encoder coordinate:
  0 mm at home near the conveyor and positive travel toward the peeler, up to
  400 mm. The operator confirmed that the encoder reads about 190 mm at the
  middle of the slider and 0 mm at home. The panel has editable maximum
  position (0..400 mm), speed, absolute target, step, and return-home controls.
  Its default speed is 450 mm/s, adjustable while stopped up to 600 mm/s,
  with 225 mm/s² acceleration and deceleration, matching Motor 1. A move
  requires fresh Motor 1 feedback in the operator-set
  clearance range, default 0..150 mm. The Motor 7 panel lets the operator
  set that upper limit from 0 to 400 mm. The backend stops a move if
  Motor 1 leaves the allowed range or its feedback goes stale. The
  Operation sequence transfer fields require measured encoder targets before
  the full sequence can start. Motor 7 moves wait for fresh position feedback
  and require Motor 1 within the applied clearance range.
- The combined launch owns each slave once. Slave 0 contains physical
  Axes 1/2/3 (Motors 1/2/6); slave 1 contains Axes 4/5/6 (Motors 7/3/5);
  the single-axis slave 2 contains Motor 4 (physical Axis 7).
Commands may be issued step by step or concurrently when the machine sequence
eventually requires it.

The 0.5 s acceleration/deceleration time is the ramp to/from a requested speed,
not a guarantee that every positioning move reaches that speed. Short moves
must decelerate early. Motor 6's 140 mm step has sufficient distance to
reach the current speed cap and brake with its 120 rpm/s ramp. Motors 2–5 are intended to
run simultaneously in part of the sequence; staged combined-load validation
is required before using all their caps together. Exact official catalog
sources and calculations are in `vendor/oriental_motor/MOTOR_SPEED_SOURCES.md`.

## Build and run

```bash
cd ~/kyutech/azd3a_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select motor_controller
source install/setup.bash
```

Start the combined backend and GUI:

```bash
ros2 launch motor_controller yuzu_peeler.launch.py
```

This launch starts the integrated backend and GUI for all seven motors. The
three-slave mapping requires live feedback/identity validation before any
motion command; Motor 4's new drive has not yet been moved under this launch.

To inspect the GUI while EtherCAT and motor controllers are disconnected, run:

```bash
ros2 launch motor_controller yuzu_peeler.launch.py gui_only:=true
```

This opens the same Manual control and Operation sequence tabs without starting
`ros2_control_node`, controller spawners, motor guards, or robot state publisher.
The GUI shows **BACKEND OFFLINE**, and motion buttons stay disabled because no
enabled drive feedback is available. Input fields and sequence labels remain
visible for layout review. Close this preview before starting the normal launch.

The machine banner summarizes guard topic connections and fresh axis feedback.
Each motor panel shows its own feedback state. Motion buttons remain disabled
until both the guarded backend subscriber and that motor's fresh feedback are
present. Fresh feedback does not prove the drive is alarm-free or enabled.
If Motor 2 or Motor 6 feedback becomes stale during rotation, the GUI stops
refreshing that speed command and sends repeated zero-speed commands. The
controlled stop buttons remain available while their command backend is
  connected. Linear depth panels include 0..30 mm position bars; Motor 5 includes
a runtime-zero-relative −180°..+45° bar by default. The GUI reports command transmission and
live feedback. Motor 6 also reports backend indexing, interrupted, and
settled-completion states; the other motors do not report motion-complete events.
Select **Show hardware & motion details** below the motor panels to view each configured
range, velocity, acceleration, and deceleration. These values are read-only in
the GUI and mirror the guarded backend settings.

Motor 1 entries are in millimetres. The GUI aligns them to the 0.0012 mm
encoder count before publishing and uses a 1 mm default step. Motor 2 entries
are in rpm (416 rpm cap); its acceleration and deceleration fields
default to 832 rpm/s and remain operator-adjustable within the guard. These
are software profiles, not manufacturer acceleration ratings. While rotation is active, the GUI
refreshes the command so the existing 0.5-second watchdog does
not stop it. Motor 3 and Motor 4 entries are absolute millimetres from their ABZO
coordinate. The **Move Motor 3 + Motor 4 to entered targets**
button sits between the Motor 1/3/4 and Motor 2/5/6 panel rows and sends both
absolute slide targets from the Manual control entries.
The paired **Step − / Step +** buttons update both targets in the same
direction from each motor's fresh encoder position using its Step (mm) field, clamp targets to 0–30 mm,
and send the resulting commands together.
The individual Motor 1/3/4 step buttons also use fresh encoder position;
the Target (mm) boxes are updated to show the new step command. Typed Move
commands continue to use the entered absolute target. A step is rejected if
the required position feedback is missing or stale.
Each slide's Manual control panel displays its 0.1..40 mm/s available speed
range and has a separate speed entry and Apply button. Manual Move, Step, and
Return commands also apply the entered speed before sending the position target.
The peeling step reads independent **Motor 3/4 peel speed (mm/s)** entries from
the Operation sequence tab when it starts; these apply to the initial grip,
contour feed, and release.
Both targets must pass their individual 0–30 mm guards and both backends must
be ready before either command is sent. The GUI sends the two ROS commands
consecutively; it does not guarantee synchronized arrival or completion.
Motor 6 entries and feedback are belt speed in mm/s, with a
read-only 140 mm index step. The first step captures the stopped position
as the grid reference; subsequent targets use the index number and that same
reference, without accumulating previous stop errors. The backend generates
an absolute CSP position trajectory internally. Continuous Motor 6 manual
speed is disabled; use the **CSP jog (mm)** buttons for realignment, then
reset the reference at the visible fixture mark. **Resume interrupted step** returns to the retained target
after a stop; it does not add another step. It uses the current Manual control
Motor 6 speed and Acc/Dec fields, allowing a slower retry of an interrupted
index without changing its absolute fixture target. **Reset step reference here**
deliberately replaces the grid at a stopped position. A backend
restart also requires a new grid. The prominent rotary stop sends repeated controlled
zero-speed commands to Motors 2 and 6. Closing the GUI publishes repeated Motor 2 and
Motor 6 zero commands; position axes remain holding their last guarded targets
until the backend shuts down.

The Operation sequence tab has eight actions: Motor 6 index, camera/fixed-data
snapshot, Motor 1 pierce, Motor 1 lift, Motor 2 rotation, Motor 5 peeler
setup at the selected side/top start, coordinated Motors 3/4/5 contour peel,
and Motor 1 return home.
The Motor 2 rotation stage uses the editable **Motor 2 speed (rpm)**
(default 250 rpm), **Motor 2 direction** (CCW or CW; default CCW), and the
manual Motor 2 acceleration/deceleration entries.
Motor 2 CW commands negative rpm and CCW commands positive rpm in the
current physical wiring. The manual Motor 2 direction buttons use the same mapping.
The full runner waits for Motor 2 feedback to reach 90% of the requested
speed before peeler setup. Motor 2 remains rotating through setup and peeling and receives
repeated watchdog commands; the GUI sends repeated zero-speed commands after
the peel completes, on a failed stage, or when the sequence stops. A selected
Motor 2 rotation step can be run individually; use **Stop Motor 2** or
**Stop motors** if the peel step will not follow.

**Peel orbit mode** defaults to **Side start (0°)**: setup checks Motor 5 at
0°, then the peel grips at 0°, sweeps to −100°, returns to −90°, and retracts.
Choose **Top start (−90°)** to have setup move Motor 5 to −90° with the slides
retracted; the peel grips there, sweeps to +10°, returns to 0°, and retracts.
Both modes use the saved contour and end with Motor 5 at its 0° origin.

**Run full sequence** starts at the conveyor index
and automatically runs the remaining actions one by one. It waits for the
conveyor's stopped target before capturing new camera messages, then uses
that one snapshot for both Motor 1 moves and the contour peel. If camera
messages do not arrive within 10 seconds, or any stage fails, the runner
stops without sending the next target. **Execute next step** advances only after the
feedback-checked Motor 1 or peel command succeeds; conveyor indexing still
requires stopped completion before advancing. **Execute selected step** runs
any chosen action independently, then sets **Execute next step** to the
following action after successful completion. A failed action leaves the
sequence pointer where it was.

Choose **Camera snapshot** and press **Capture snapshot** while the fruit is
visible for individual testing, or use the full runner to capture automatically
after the conveyor stops. The GUI
requires fresh `/yuzu/y_offset_mm` and `/yuzu/contour_point_offsets` samples
close in receipt time, validates the 72-ray contour, then saves the camera
offset and contour in the GUI for this cycle. Pressing **Capture snapshot**
manually sets **Execute next step** to Motor 1 placement, even if the conveyor
step was skipped for a test. **Execute selected step** can also run placement
or contour peeling from this saved snapshot after their usual motor position
checks pass. Capture does not freeze the other Operator inputs.
The Operation sequence tab displays a scrollable 25-row plan after capture:
Motor 5 setup at the selected start angle, an initial grip there, and 20 later contour feed
angles with Motor 3/4 ray pairs and slide targets. In default side-start mode,
Motor 5 returns from -100° to -90° with the slides held at their final feed
targets, the slides retract at -90°, and Motor 5 returns to 0° at 20 rpm
(120°/s). In top-start mode it returns from +10° to 0°, then retracts there.
The Manual control
panel's Motor 5 cap remains 150 rpm, with a 20 rpm manual default. Within the
sequence, the final return uses 20 rpm.
Editing blade center distances, contour corrections, or top/bottom offsets
recalculates the displayed targets from the
saved contour. Invalid inputs or out-of-stroke targets appear above the table.
Below the table, the equation shows the two mirrored camera rays used per blade,
their average radius, and the slide command. The command subtracts the camera's
3 mm inset from each blade's center distance, then adds its contour correction
and the top/bottom offset scaled by the selected fade angle. The GUI uses
0 mm peel depth.
The contour step passes the saved contour to the coordinator via
a temporary JSON file, so loss of camera view after lifting does not change
the feed targets. Resetting the sequence clears the snapshot; restarting the
GUI also clears it. The camera messages lack a fruit ID or capture timestamp,
so the operator must ensure both samples belong to the visible fruit.

**Motor 1 placement correction (mm, +down)** adds a signed mechanical offset
to the camera-derived pierce position; the lift starts from that corrected
insertion target and moves upward by the selected distance.
**Motor 3/4 contour correction (mm, +in)** separately shifts
each blade's computed feed target. Positive values feed farther inward and
negative values retract farther. **Motor 3/4 top/bottom offset (mm, +in)**
adds a separate correction centered at Motor 5 -90°, where Motor 3 averages
the 180°/0° rays and Motor 4 averages the 0°/180° rays. The side-start grip
at 0° has no top/bottom offset; the top-start grip at −90° receives the full
offset. The **Top/bottom offset fade** sets the ramp angle around −90°: 5°
by default, or 0° to apply it only at the −90° sample.
**Initial grip hold before sweep (s)** sets an optional pause after Motors 3/4
reach their grip targets. It defaults to 0 seconds and accepts 0..30 seconds.
**Motor 3/4 peel lag limit (mm)** sets the allowed measured tracking error
during the sweep. It defaults to 5 mm and accepts 0.1..10 mm; exceeding it
stops the sequence. A larger value tolerates more delay between the blade
positions and planned contour.
The Motor 5 sweep speed is prepared before the grip command, so no fixed
pause is added after the grip reaches target.
**Motor 5 sweep speed (deg/s)** controls normal sweep motion in either orbit.
**Motor 5 fade speed (deg/s)** controls the slower region around the -90°
top/bottom offset, from 1°/s up to the normal sweep speed (default 5°/s).
The coordinator requests the slower speed before entering the offset ramp
and restores normal speed after it, or before returning to release if the
ramp reaches the -100° sweep endpoint. The final return home remains 20 rpm.
All corrected targets must remain within
Motor 1's applied maximum and the slides' 0..30 mm guards. These corrections
are read when their motion step starts. Placement reads the current camera
frame position, home, allowance, placement correction, and selected lift mode;
the placement geometry is then retained so lifting starts from the target
that was actually commanded. The selected lift mode and value are read again when
lift starts. **Lift by distance** subtracts the entered distance from the
insertion target. **Lift to encoder position** commands the entered absolute
Motor 1 encoder position; its number must be smaller than the insertion
position and no smaller than home. Contour peeling reads the current Motor 3/4 center distances,
separate corrections, and Motor 5 sweep speed. These can be adjusted after
lifting without losing the saved camera contour. The peeler setup move does
not need a snapshot. The conveyor distance display is a read-only backend
fixture pitch; its operation speed and ramps are read when indexing starts.

For a demo without the camera PC, choose **Fixed demo values**, set the signed
Y offset and 5° inset contour radius, and capture a synthetic circular
snapshot. The default offset is −30 mm and default inset radius is 17 mm;
the Step 3 calculation restores the detector's 3 mm inset and targets the
outer surface. The other editable fields include the Motor 1 frame encoder
(default 204 mm), lift distance (default 155 mm), blade center distances (default
35 mm each), and Motor 5 sweep speed (default 10°/s, maximum 180°/s). Motor 6's index distance
remains read-only from its backend. The Operation Sequence tab has its own
Motor 6 speed (default 100.0 mm/s) and Acc/Dec fields (120 rpm/s each), so
the full run does not inherit values left in Manual control. A manually selected lift still requires
Motor 1 to be at the calculated pierce target; selected pierce requires Motor 1
at its configured home position within 0.1 mm. The GUI reports the measured
start position if that check fails. Motor 5 setup can be selected without a
camera snapshot; it requires both slides at 0 mm and Motor 5 at runtime zero.
The selected contour step requires both slides at 0 mm and Motor 5 at 0°.
The GUI reports command
success only after the child command verifies feedback.
Each operation step unlocks when its required motors have fresh feedback and
CiA-402 Operation Enabled status (`(statusword & 0x006F) == 0x0027`). This lets
an operator test Motor 1 or Motors 3/4/5 without requiring the other drives.
The banner still shows readiness for all six mapped motors.

Motor 5 zero capture requires fresh feedback and an operator confirmation that
the mechanism is stationary and at the intended reference pose. Since the
available interface does not expose an independent drive-stopped signal, the
operator remains responsible for confirming that condition.

### Motor 6 accuracy and commissioning

The distance loop runs in the guard at 200 Hz, independently of the GUI's
100 ms display refresh. It retains the absolute target while braking and
approaching, and declares completion only after the error is within 0.02 mm
of encoder-derived travel and measured motion has settled. Status shows the
remaining signed encoder error. Heartbeat/feedback loss, a missed control
deadline or a movement timeout interrupts the step instead of reporting success.

The requested 140 mm is a nominal value for
12 fixtures. It has not been physically calibrated. Count scaling, belt slip,
stretch, gearbox backlash and fixture placement can affect actual belt travel;
the software settling threshold is not a conveyor accuracy guarantee. Check
marked-belt travel and repeated full circuits on the real machine before using
the fixture load. See `MOTOR6_INDEXING.md` for validation and calibration notes.

## Motor 4 troubleshooting record

The combined two-slave launch has been physically validated for step-by-step
Motor 1, Motor 2, and Motor 4 control. Expected EtherCAT state is both slaves
OP with a complete domain working counter (observed 6/6).

If the master repeatedly alternates `0x08` and `0x0C`, inspect individual
slaves and AL register `0x0134`. Code `0x001B` is a SyncManager watchdog and
means a slave requested into OP is not receiving its cyclic output PDO. Do not
raise motor speed until the domain working counter is complete.

If the Motor 4 guard accepts a target and the raw topic changes, but `0x607A`
stays equal to `0x6064`, check for a finite CSP `position_startup_tolerance`
on the Motor 4 module. The combined configuration intentionally delegates
startup synchronization to `motor4_peeling_slide_guard.py`; reintroducing the
plugin latch can permanently override valid guarded commands during concurrent
controller startup.

Full engineering record: `MOTOR4_COMMISSIONING_POSTMORTEM.md`.

## Historical commissioning record (through 2026-09-22)

The values below record the system state at that date; current limits and
profiles are listed in the Safety boundary above and in the source register.

- Motors 1, 2, and 4 have been physically controlled from the combined GUI.
- Motor 6 standalone commissioning passed at +1 output rpm: smooth forward
  motion, watchdog stop, zero final velocity, and no drive alarm.
- Motor 6 was initially software-integrated into the combined GUI with a 50 rpm
  (78.54 mm/s) guard, 25 rpm/s ramp, live belt-speed display, and global
  rotary stop.
- The combined Motor 6 GUI path and expanded speed range have passed software
  tests and build/launch loading, but still require staged physical validation.
  Begin at the GUI default 10 mm/s, then increase in deliberate steps before
  trying 78.54 mm/s. The GUI defaults are Motor 3/4 step 1 mm, Motor 5 angle 0°
  with a 90° step, and Motor 6 belt speed 50 mm/s.
- Repository test result at closeout: 21 tests passed; combined xacro expansion,
  ROS package build, and launch-description loading passed.
- Motor 3 standalone commissioning passed its 2 mm round trip at 8 mm/s and
  50 mm/s^2 before the supervisor-requested 80% speed update. The driver now has a third CiA-402 state machine, the combined
  backend maps slave 0 Axis 3 through `motor3_position`, and the GUI is unlocked
  behind subscriber/feedback guards. Software validation passed 23 repository
  tests plus 51 driver test results (zero failures). Combined physical testing
  must begin with feedback inspection and a 0.1 mm move.
- The first combined Motor 3 GUI test passed: 0.2732 mm start to a 0.373 mm
  target settled at 0.3727 mm with no alarm, then Return to 0 mm settled at
  exactly 0 counts with no alarm. The operator confirmed smooth physical motion
  in the required forward direction; combined Motor 3 commissioning is complete.
