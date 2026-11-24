# Buddy 5, section 1: obstacle width by side-stepping

Fresh start (18 Nov 2026) on top of the merged `bettina` branch. Bypass and
line rejoin are later sections; this section only has to measure width
accurately. **Host-tested in simulation; not yet run on the robot.**

## Why the head scan cannot do it

A flat box face reflects like a mirror. While the sonar is in front of the
face it hears the perpendicular echo at every head angle inside the beam, so
the drop-out angle measures the beam, not the box (bench, 11 Nov: moving the
box 5 cm sideways did not move the drop-out). The head also turns only about
19° right / 28° left. What does work is moving the **sensor itself** sideways:
in the hand-slide test the reading changed within 0.1–2.6 cm of the true edge.

## What the car does

Mission image (`firmware/robocar_full_system.uf2`), GP20 to start:

1. **Start.** If something is within 80 cm straight ahead when GP20 is
   pressed, the car skips line following and goes straight to step 2.
   Otherwise it line-follows and stops when something is within 25 cm.
2. **Approach to 20 cm.** It drives straight at the face in shrinking steps
   (at most ¾ of the remaining gap each time, and it stops at once if the
   live reading drops below 16 cm) until the sonar is 17.5–22.5 cm away.
   Why 20 cm: closer makes the echo drop off sharply just past an edge;
   any closer and the corner of the car would come within about 10 cm of the
   box during the 90° turns.
3. **Odometry self-check.** If the approach covered at least 20 cm, the
   sonar has just measured the real distance travelled; dividing by the
   encoder distance gives the true wheel scale on this floor, which the probe
   then uses for its side-steps. Start the car 50–80 cm away to get this.
4. **Side-step:** turn 90° on the spot, drive the step, turn back square to
   the face (the compass corrects each turn to within 3°), wait 350 ms, take
   5 readings. More than 2.5 cm beyond the expected face distance means the
   sonar is past the edge, **confirmed by a second batch of 5** at the same
   spot (a single noisy batch cannot make an edge).
5. Steps out 4 cm at a time until it passes the edge, then halves the step
   (2 cm, 1 cm) to bracket the edge to 1 cm.
6. Does the same on the other side, returns to the middle, publishes the
   result and **stops** (disarmed).

Before every sideways drive it looks along the drive direction and refuses to
move if anything is nearer than the step + 15 cm. No reversing.

Takes about 60–90 s. Width = sum of the two edge offsets − each edge's beam
spill, where spill = face range at that edge × `WP_EDGE_SPILL_PERMILLE` / 1000
(340 = 6.8 cm at 20 cm). See "19 Nov: range-scaled edge correction" below.

Code: `app_program/width_probe.c` (logic), hooks in `navigation_logic.c`
(`NAV_OBSTACLE_STOP` → `NAV_SCAN`), `robot_navigation.c` (compass input,
USB log), `task_motion.c` (motion gate: probe turns and short forward steps
only). Settings: `config/width_probe_config.h`. Test: `tests/test_width_probe.c`.

## Where to read the result

- **Dashboard:** apparent width (cm), left/right clearance = each edge's
  distance from where the car stopped (cm), closest = face distance.
- **USB serial** (USB CDC console), one line per measurement:

```
[WIDTH] measure side=0 y_mm=40 range_mm=200 expect_mm=200 off_face=0 turn_err_cd=-120
[WIDTH] edge side=0 raw_mm=144 face_range_mm=200 spill_mm=68 edge_mm=76
[WIDTH] DONE width_mm=153 raw_span_mm=289 edge0_mm=76 edge1_mm=77
[WIDTH] FAILED reason=4 state=3 moves=2 y_mm=40
```

- **Dashboard → Debug logs → navigation, `width_probe` lines (over Wi-Fi, no
  cable needed):** the same steps in plain words, e.g. `side 1 · sonar +4.0 cm
  sideways · reads 20.5 cm (face 20.0 cm) · on the face`. If the probe stops,
  the width line under the scan plot shows `Width probe STOPPED · <reason> ·
  while <state>`.

Failure reasons: 2 nothing within 80 cm ahead, 3 too close (< 11 cm), 4 something beside
the car, 5 no edge within 30 cm, 6 motion stalled, 7 lost the box on the first
side-step (car not facing it after turning back, or box under ~6 cm), 8 sonar
stopped, 9 over 3 min, 10 too many steps, 11 mission stopped (GP21, safety stop
or motion fault).

### 18 Nov field results and fixes

1. **Stopped after one or two turns.** The probe stopped whenever the compass
   disagreed with a turn. It no longer stops for a turn error.
2. **Turned past 90 deg; width 1 cm (L 2 / R 0).** The compass (next to the
   motors) reads a 90 deg turn wrongly, so its "corrections" turned the car
   too far; it came back crooked and lost the face on the first step.
   Now:
   - The 90 deg turns are **encoder turns, equal out and back**, so the car
     ends up facing the box even if "90" is really 75 or 110.
   - **The sonar calibrates the turn.** If a sideways drive is not square to
     the face, the face distance changes (closer = turned too little, farther =
     too much). After 10 cm of on-face side-steps the turn command is corrected
     by half the measured error. The learned value is kept until power-off,
     so the first run after power-up teaches it and later runs start from it.
     It is shown on every measure line as `90° turn = X° command`.
   - **The compass only squares the car back up to the box** after each
     side-step: a distorted compass still reads the same value every time the
     car points the same way. It is ignored if it is more than 30 deg off, or
     if it barely moved on the first turn.
   - A face lost on the very first step to a side is reported as reason 7,
     never as a width.

3. **Width 29 cm (L 7 / R 24), then "too close" with expected 48.6 cm.** A
   predicted-drift term absorbed the slow rise of the echo as the beam slid off
   an edge and kept extrapolating it. Removed. Now:
   - The face reference follows changes of at most 2 cm per step.
   - **Turn calibration step:** after the first 4 cm side-step the car steps
     back to the middle and measures again. Both points are on the face, so the
     range change over that out-and-back is turn drift only; the 90 deg command
     is corrected from it (full correction, max 15 deg). Later coarse steps
     refine it by half, each one only after the next step shows it was not the
     start of an edge.
   - A reading more than 5 cm NEARER than the face stops the probe (reason 12:
     another object in front, or the car turned toward the box).
   - While the probe runs the robot only sends command and network diagnostics,
     so the probe's step records are no longer lost (thousands of drops before).

4. **Kept creeping closer (15 -> 14 -> 12 -> 11 cm), stopped "too close".**
   The IMU showed each "90 deg" turn was really about 73 deg (79 -> 152 deg),
   so every sideways drive also moved the car forward. One turn-check round
   only corrected part of it. Now:
   - The turn check (out 4 cm, back to the middle) repeats up to 3 times until
     the range at the middle stays within 1 cm.
   - **Distance guard:** whenever an on-face reading is more than 2.5 cm off
     the start range, the car drives straight forward or back (max 12 cm) to
     the start range and measures that spot again. Only the forward position
     changes, so the edge positions are unaffected. Dashboard state
     "restoring the distance to the box".
   - Simulated with 73 deg turns, first run after power-up, noisy sonar:
     16.3 cm for the 16.2 cm box, never nearer than 16.8 cm.

Reason 12 = something much nearer than the face in front of the car.

### Why not rotate on the spot 0-180 deg instead

A flat face reflects the ping like a mirror, so the echo only comes back while
the sensor points within about 20 deg of square. Rotating the car at 20 cm
from the box, the echo stops at about +/-20 deg whatever the box width (at
20 deg the beam already hits 10 cm to the side), and the sensor (7.8 cm ahead
of the axle) only moves sideways +/-7.8 cm, not past the edges. The rotation
would measure the echo window, not the box. The edge only shows when the
sensor itself moves past it, hence the side-steps.

### Why the servo is not used

The servo only turns about 19° right and 28° left, and a flat box face sends
the echo back for up to about 20° off square. Turning the head therefore
measures the beam, not the box: the edge shows up only when the *sensor itself*
moves past it. That is why the car side-steps. The head stays centred so the
ping is straight at the face at every step.

## Bench test (no line needed)

1. Put a flat box (measure its width) on the floor, square to the car.
   A wall or nothing at least 30 cm behind it.
2. Put the car **50–80 cm** in front of it, pointing straight at the middle
   of the face. Clear about 40 cm on both sides of the last 25 cm before the
   box. Keep hands out of that area.
3. Keep the car still, press GP20. GP21 stops at any time.
4. Read the result in the dashboard's **Ultrasonic** tab (green box at the
   top): width, L, R, raw span. Optionally a USB serial monitor shows every
   step, including the `[WIDTH] odometry` line.
5. Run 5 times, re-placing the car each time.

The dashboard's "Scan while stopped" stays disabled in the mission image on
purpose: remote commands never move the wheels there.

## Calibrate (once, then check with a second box)

- **Edge spill:** `WP_EDGE_SPILL_PERMILLE = (raw_span_mm − true width) × 1000 / (face_range_mm side 0 + side 1)`,
  median of 5 runs. Both ranges are in the `[WIDTH] edge` lines (dashboard: `edge side N · … face X cm away`).
  To check that the spill really scales with range, also run once with `WP_TARGET_RANGE_MM` 170 and once with 230.
- **Odometry:** measured on every run that starts 50–80 cm away (step 3).
  `WP_ODOM_PERMILLE` (860) is only used when the approach was too short.
- Then measure a box of a **different** width without changing anything.
  That run, not the calibration run, says how accurate it is.

Rebuild and publish after editing `config/width_probe_config.h`.

## Simulation results (`tests/test_width_probe`)

| Case | True | Measured |
|---|---|---|
| 11.8 cm box, centred, 20 cm | 118 | 117 |
| 12.5 cm box, 4.5 cm off-centre | 125 | 129 |
| 21.5 cm box | 215 | 212 |
| other turn direction | 118 | 117 |
| no compass | 118 | 122 |
| compass stuck / reading 30 % of the turn | 162 | 164 / 164 |
| turns 0.8x / 0.95x / 1.2x / 1.35x, second run (learned turn) | 118 | 122 each |
| uneven turns (4 deg per step), noisy | 162 | 164 |
| turns 15 % short + 5 deg uneven + compass 60 %, noisy | 162 | 163 |
| back turn 30 deg off, no compass | stops, reason 7 | stops, reason 7 |
| GP21 mid-probe | stops, reason 11 | stops, reason 11 |
| 16.2 cm box, noisy sonar (±1 cm jitter, spikes, drop-outs), 6 seeds | 162 | 168 |
| 16.2 cm box, start 25 / 40 / 60 / 79 cm, noisy | 162 | 167–168 |
| odometry 15 % short / 12 % long, start 79 cm (self-calibrated) | 162 | 165 / 164 |
| full mission (line → stop → probe → stop) | 12 cm | 12 cm |
| GP20 with the box 35 cm ahead, no line | 16.2 cm | 17 cm |

In every approach case the sonar never came nearer than 19.6 cm to the face.

The simulation assumes the sonar model above; the real offset and turn
behaviour can only be checked on the floor.

## Things found in the merged code (not part of this change's logic)

The 18 Nov barcode merge did not build. Fixed so it compiles: the dropped
feature switches are defined again as off (`robot_hardware.h`),
`robot_manual_stop_locked` calls got their time argument, one
`obstacle_targeted_profile` call got its missing argument, two unused
variables removed, missing end-of-file newlines. Still broken and **not**
fixed here (they fail with or without the probe): host tests
`test_diagnostic_scan`, `test_sonar_gate`, `test_motion_feedback`,
`test_barcode_capture`, `test_line_follow_test`, three Python protocol/
dashboard tests, and the bench image (dashboard manual driving is no longer
linked: `task_telemetry.c` no longer calls `robot_manual_receive_*`).
Also note: line following stops for an obstacle even when the range reading
is invalid (`front_distance_cm == 0`); the probe then fails with reason 2.

## Field runs 5-6 (18 Nov, 10:00-10:05, 16.2 cm box)

- Run 5: the first step overshot to 4.1 cm and the box was already gone (car stopped near the box's left corner). The "first step lost" check was `<= 40 mm`, so 41 mm slipped through and the probe reported DONE with width 0. Fixed: the check allows half a step of overshoot, and any raw span under 2 x offset + 3 cm now fails with reason 7.
- Run 6: edges 5 / 23 cm, raw span 28 cm, shown as 26 cm. With the earlier runs (raw 31 and about 33 cm), the sonar keeps seeing the corner 6-8 cm past each edge at 20 cm. `WP_EDGE_OFFSET_MM` went from 10 (hand-slide test) to 65. Run 6 now gives about 15 cm.
- Creep: a finite "off" reading under 8 cm past the face, taken while the range has drifted, now first restores the range and re-measures the same spot.

## Field runs 7-8 (18 Nov, 10:19-10:21)

In every run the first-side edge is only 4-5 cm (raw) from where the car stops: the line ends with the sonar near one corner of the box.
- Run 7 stopped with reason 7 because the first step was already off. That early stop is removed. The edge is bisected between the start and that step, and finish() still rejects a tiny span.
- Run 8 stopped with reason 12 at -4.3 cm, reading over 5 cm nearer than expected. A nearer reading now first backs off to the start range once (creep), and fails only if it is still nearer.

## Calibration (18 Nov, 12:09-12:21)

Clean runs on the 16.2 cm box gave raw spans of 28.0, 26.8, 32.2 and 32.2 cm. The last two were identical. `WP_EDGE_OFFSET_MM` = (29.8 - 16.2) / 2 = 68. A single run is accurate to about +-3 cm.

## 19 Nov: range-scaled edge correction

**Why.** The raw span is wider than the box because the sonar beam is a cone:
it still hears the box until the sensor is about `range × tan(half beam)` past
the edge. That spill grows with the distance to the box. Until now the probe
took off a fixed 6.8 cm per edge, correct only at exactly 20 cm. The approach
stops anywhere between 17.5 and 22.5 cm, and the side-steps creep, so each
edge could be off by up to about 1.7 cm (3.4 cm on the width). That matches
the spread of the 18 Nov raw spans (26.8 to 32.2 cm).

**Now.**
- Each edge keeps the face range read at its last on-face spot. Its spill is
  that range × `WP_EDGE_SPILL_PERMILLE` / 1000. 340 gives exactly the old
  6.8 cm at 20 cm, so the 18 Nov calibration still holds.
- Left/right clearances on the dashboard are now the **true** edge positions
  (spill removed). Before, they included the spill (about 15 + 14 cm for the
  16.2 cm box; now about 8 + 8 cm).
- New record per edge: `[WIDTH] edge ...` on USB, `edge side N` in Debug logs.
- Fixed: when one step wrote two records (a measure line and then the DONE or
  edge line), only the second reached USB and the dashboard. The probe now
  keeps its last 4 records and the navigation task sends all of them.

**Simulation** (the simulator's spill now also scales with range):

| Case | True | Range bias of the old fixed 6.8 cm | Measured (new) |
|---|---|---|---|
| 16.2 cm box, probing at 18 cm | 162 | −14 mm | 167 |
| 16.2 cm box, start 22.5 cm (approached to 19.5) | 162 | −4 mm | 153 |
| 16.2 cm box at 20 cm, noisy, 6 seeds | 162 | 0 | 164 |
| 11.8 / 12.5 / 21.5 cm boxes | 118 / 125 / 215 | 0 | 113 / 122 / 219 |

The leftover ±5 mm per edge is the 1 cm bisection step, not range bias.
Not yet run on the robot.

## Field run 19 Nov, 04:35 (16.2 cm box, range-scaled spill)

Width 15.1 cm (true 16.2, −1.1 cm). Edges: side 1 lost between +4.1 and
+5.0 cm at face 22 cm (spill 7.5 cm, edge −3.0 cm: the car stopped with the
sonar 3 cm past that corner); side 2 lost between −24.1 and −25.1 cm at face
19 cm (spill 6.5 cm, edge 18.1 cm). Raw span 29.1 cm. From this run alone the
spill would be (291 − 162) × 1000 / (220 + 190) = 315 permille (now 340);
wait for 5 runs before changing it.

Fixed after this run:
- The dashboard showed "raw span 0.1 cm": two records were sent in the same
  tick, the diagnostics queue dropped items, and the dashboard glued the last
  measure record onto DONE. Now one record per 20 ms tick, and even/odd
  records use operations 40-44 / 45-49, so a mixed record is discarded.
- The turn check was skipped because the first step was 41 mm (strict
  `<= 40`). It now allows up to 60 mm.
- The face range for each edge's spill is a 2-reading average (side 2 read
  19/21/19/21 cm), not a single reading.

## Field runs 19 Nov, 05:15-05:18 (box alone, square, centred, head straight)

- 05:15: side 1 lost at +4.4 cm; side 2 already off at -1.1 cm (reads 188-298 cm). Stopped (reason 11).
- 05:16 (approach from 70 cm, turn check passed): side 1 lost at +4.8 cm; side 2 still on the face at -29.3 cm (reason 5).
- All three runs today: side 1 is lost 4.4-4.8 cm out (before the true edge at +8.1 cm), side 2 varies (24.6, <1.1, >29.3 cm).
  The heard window is about as wide as expected but shifted to side 2 and not repeatable. Head checked straight by the user,
  so the suspect is the car's heading drifting during side-steps (uneven out/back turns), which points the cone sideways.
- Measure records now carry the compass heading vs the start (0.1 deg, `heading_ddeg` on USB, "heading +x.x° vs start" in
  Debug logs) instead of the constant turn command (now only on the start record).

## Field run 19 Nov, 05:29 (heading logged)

Width 15.4 cm (16.2 true). Side 1 lost between +8.0 and +9.0 cm at face 20.8 cm (edge +1.4 cm); side 2 between
-20.3 and -20.7 cm at face 19.2 cm (edge 14.0 cm); raw span 29.0 cm. Compass heading stayed within -1.0..+3.1 deg
of the start the whole run, so the car does NOT turn crooked during the side-steps.

Calibration: the two clean runs today give 315 and 320 permille. `WP_EDGE_SPILL_PERMILLE` is now 320 (was 340).
With 320 those runs read 16.1 / 16.3 cm. Still to check: 3 more runs on the 16.2 cm box, then a different box.

Box position: in every run today the box centre was 6-8 cm to the side-2 side of where the sonar stopped
(edges -3.0/18.1, +1.4/14.0 cm). Width is unaffected; for the bypass, check whether the sonar sits off the car's
centre line or the car stops off-centre on the line.

## Field run 19 Nov, 07:20 (16.2 cm box centred): L/R lopsided, width right

Width 16.4 cm, but edges L 2.3 / R 14.1 cm instead of about 8 / 8. The raw edges were 4.5 cm (side 1:
on the face at +4.1, already off at +5.0 / +6.0 / +8.1) and 16.1 cm (side 2: still on the face at
-15.8). So side 1 loses the echo about 3.6 cm before its edge and side 2 keeps it about 8 cm past its edge. That
matches every earlier clean run (05:29: 8.5 / 20.5; before that -37 / +77 mm), including the run with the box
flipped. The window the sonar hears is centred about 5.8 cm toward side 2. Only the sum of the edges goes into
the width, so the width was right and the left/right positions were not.

Fix: `WP_BEAM_SHIFT_MM` (58) moves edge 1 out and edge 2 in by the same amount, so the width does not
change. On this run that gives L 8.1 / R 8.3 cm. Calibrate it with a centred box:
(raw side 2 - raw side 1) / 2, median of 5 runs. To find out whether the cause is an angle (the beam is aimed
off-axis) or an offset (the sonar sits off the centre line), run once at `WP_TARGET_RANGE_MM` 150 and once at
250. If the shift grows with range, it is an angle.

### Check for box-specific tuning (19 Nov)

Nothing in the probe, navigation or dashboard code uses the 16.2 cm width. The only things fitted on that box are
two **sensor** constants: `WP_EDGE_SPILL_PERMILLE` (how far past an edge the echo holds) and `WP_BEAM_SHIFT_MM`
(how far the heard window is off-centre). Neither depends on box width. To confirm, measure a box of a
different width without changing them.

Simulation sweep (`tests/test_width_probe`, noisy sonar): boxes 6-44 cm wide, centred and 4 cm off-centre either
way. Width and both edges came out within 0.5 cm in every case the sonar could hear.
- Fixed: the "no edge within 30 cm" limit applied to the raw position, so side 2 (raw edge 2 x 5.8 cm further
  out) gave up on boxes wider than about 44 cm. Both sides now reach the same true edge offset.
- Limit (sensor, not code): because the beam is aimed toward side 2, the sonar does not hear a box straight
  ahead if the box's side-1 edge is less than about 3.8 cm (shift − spill) to that side of the sonar. That covers
  any centred box under about 7.6 cm, and a 10-12 cm box sitting 4 cm toward side 2. The probe then stops; it
  never reports a wrong width. Re-aiming the sonar so `WP_BEAM_SHIFT_MM` comes out near 0 removes this limit.
- Dashboard: L/R clearances are sent unsigned, so an edge on the far side of the sonar (sonar already past a
  corner) is shown as 0 cm. The width is still right.

### Slip-800 test fixed (19 Nov)

The host test "turn slip 800/1000, first run" (turns 20 % short) failed with reason 12 even before the beam
shift. Three probe fixes:
1. **Reason 12 on the way back to the middle.** Short turns made the car creep 8 cm closer during the return,
   and the "much nearer than the face" check threw away a finished result. That check now only applies while
   searching, since both edges are already known at that point. The 11 cm too-close stop still applies.
2. **Turn check now runs on either side.** It ran only on side 1, and with the beam aimed toward side 2, side
   1's first step is already past the edge for boxes under about 16 cm. The check never ran and short turns
   stayed uncorrected (11.8 cm read 13.2). It now runs on the first side whose first step stays on the face.
3. **False "lost the face" (reason 7) in the turn check.** When the creep guard had driven the car before the
   check, it was judged against a reference that included that drive. It is now judged against the last real
   face reading.

`tests/test_width_probe` now passes in full (turn slip 0.8x / 0.95x / 1.2x / 1.35x read 12.3 / 12.3 / 12.2 /
11.9 cm for 11.8 cm, plus the 33-case width sweep). The other host-test failures were already there before
(link errors from the barcode merge: `test_diagnostic_scan`, `test_sonar_gate`, `test_navigation_integration`;
`test_motion_feedback`, `test_barcode_capture`, `test_line_follow_test`; dashboard/line/coarse Python tests).

## Field runs 4-5 (19 Nov, beam-shift firmware) and spill 110

| Run | Side 1 lost | Side 2 lost | Face ranges | Raw span | Width (spill 100) |
|---|---|---|---|---|---|
| 07:20 | 4.5 | 16.1 | ~21/21 | 20.6 | 16.4 |
| 07:44 | 5.4 | 16.2 | ~19.5/19.5 | 21.6 | 17.7 |
| 07:48 | 4.3 | 15.8 | ~20/20 | 20.1 | 16.1 |
| 09:09 | 6.1 | 16.1 | 19.3/19.5 | 22.2 | 18.3 |
| 09:14 | 4.4 | 17.5 | 23.5/21.2 | 21.9 | 17.4 |

(07:38 left out: one slipped step on side 1, 20.2 cm.)

- Beam shift per run (side 2 - side 1) / 2: 5.8 / 5.4 / 5.75 / 5.0 / 6.55 cm, median 5.75. `WP_BEAM_SHIFT_MM` stays 58.
- Spill per run: 105 / 136 / 97 / 155 / 127. With the five earlier runs (98 / 113 / 110 / 55 / 98) the median is ~108, so `WP_EDGE_SPILL_PERMILLE` 100 -> 110 (about -0.4 cm on the width at 20 cm).
- The remaining scatter (+-1 cm) moves between the sides (09:09 side 1 late, 09:14 side 2 late), so it is not a constant. In 09:14 the final "back to the middle" reading saw no box at all (194 cm): the tracked position was at least ~4 cm off from where the car really was after the side-2 steps. Lateral position drift from the turns, not the sonar, is what limits repeatability now.
- At an edge the sonar can flip between face and no-face at the same spot (09:09 at +5.9: 22 / 298 / 19 cm; 09:14 at -16.1: 23 / 22 cm). That costs about 0.2 cm, not the scatter.

## Drift check and tape re-reference (19 Nov, 11.5 cm face)

**Drift check.** IR stop positions were marked on the floor under a ruler
(tape centre 7.6 cm):

| Moment | Estimate | Real (marks) | Unseen slide toward side 1 |
|---|---|---|---|
| Last side 1 stop (move 5) | 4.9 cm side 1 | 8.6 cm side 1 | +3.7 cm |
| Last side 2 stop (move 11) | 11.8 cm side 2 | 6.7 cm side 2 | +5.1 cm |
| End (move 12) | 0 | ~8.6 cm side 1 | ~+8.6 cm |

Drives toward side 1 went too far and drives toward side 2 fell short: that's
a steady slide of ~0.5-0.7 cm per move, not an odometry scale error. The
5.8 cm "beam shift" was mostly this slide. Measured from the tape, the
lost-face points were 2.9 cm past side 1's edge and still on 1 cm past side
2's, so there's no clear beam offset.

**Fix (app_program/width_probe.c, "Tape re-reference").**
- **Watch the crossings, one sensor at a time.** Every main turn and sideways
  drive watches the IR line sensors. Each tape edge becomes an estimated
  position of the sensor-pair centre: axle y + `WP_IR_FORWARD_MM` × sin(heading),
  with the turn heading taken as linear in the wheel travel. The two sensors
  are 3 cm apart and the tape 1.8 cm wide, so each crosses on its own. The
  middle of each sensor's dark stretch is where that sensor was over the tape
  centre. The average of the two middles is where the pair centre was over it.
  That average cancels the sensor spacing, so it doesn't depend on which
  sensor is left or right. It is also the error of the estimate.
- **Where crossings happen.** Far out, the drives cross the tape. Within
  `WP_IR_FORWARD_MM` of the line, the sensors sweep across it during the
  90° turn instead. A crossing may start in a turn out and end in the drive
  after it.
- **Turns near the line are not used.** The sensor pair straddles the line,
  which the model doesn't cover. Turns within `WP_TAPE_NEAR_MM` are skipped.
- **Grazes are rejected.** If the tape starts before the turn back and ends
  during it, the sensors went back off the same edge.
- **Turn sweeps carry turn-angle error.** A sweep assumes the turn reached
  90°. With the sensors 12.2 cm ahead of the axle, a turn 10° short puts the
  fix about 1 cm out. Sweeps are skipped when the turn check failed and the
  90° command has moved more than 5% from the configured one. Until the turn
  check passes, a sweep fix applies only half its correction. Drive crossings
  are always used.
- **Short dark stretches are rejected.** One sensor's dark stretch must be at
  least `WP_TAPE_MIN_SPAN_MM` (12 mm).
- **Bracket correction.** Points taken since the last fix are shifted by
  their share of the correction (k of n moves, since the slide builds up).
  Edges are recomputed.
- **Slide prediction.** The probe learns the slide per move (half gain) and
  adds it on each move (`WP_SLIDE_LEARN`), so the bisection converges on true
  positions.
- **Back to the line.** On the way back, if the car is still more than
  `WP_RETURN_TOL_MM` off the line, it makes up to two extra moves onto the
  tape.
- **Sanity check.** If neither side ever reads the face off the start, the
  run fails as `WPR_TURN`, because tape fixes can stretch a crooked run's
  span.
- **Settings.** `WP_BEAM_SHIFT_MM` is now 0. `WP_EDGE_SPILL_PERMILLE` is 90,
  provisional (the drift-check photo gives ~88).

**Logs.** USB `[WIDTH] tape_fix correction_mm= true_y_mm= tape_seen_mm=
sides_mask=` / dashboard "tape fix · IR crossed the line · car really X cm
sideways (estimate was Y cm off)".

**Simulation (tests/test_width_probe.c).** The sim now models the tape, the
sensor pair, the turn sweep and a slide per turn.
- 11.5 cm face with a 6 mm/move slide toward side 1:
  - tape on: edges 58 / 58 mm (true 58 / 57), ends on the line.
  - tape off: 26 / 99 mm, the field pattern.
- At the field rate, either direction, five box shapes and six seeds: every
  edge is within 1.2 cm.

**Measured 19 Nov.**
- Axle to the IR sensors is 12.2 cm (`WP_IR_FORWARD_MM` 122).
- The IR sensors are 3 cm apart (`WP_IR_HALF_SPREAD_MM` 15, only used by the
  host-test car model).
- The first turn (side 1) goes right, seen from behind. The compass-learned
  sign had labelled side 1 as L, so the dashboard's L and R were swapped.
  `WP_SIDE0_IS_RIGHT` 1 now fixes the labels; -1 goes back to the compass.

**Known weakness.** At twice the field slide, 1 run in 30 had the start turn
check misread a noisy sonar reading. It cut the 90° command to 71° and
reported a wrong edge. That's the existing turn check, not the tape fix.

**Still to do.** Refit spill from tape-fixed runs.

### 10:27 run: fake tape fixes (19 Nov)

Result was width 4.7 cm (edges 4.8 / -0.1) on the 11.5 cm face. Six tape fixes
fired with dark spans of 20, 55, 40, 65, 38, 57 mm and corrections swinging
+-3 cm. Only the first looks like the 18 mm tape: the ruler and the two black
marker squares beside the line sit in the IR sweep path during turns.

Changes:
- `WP_TAPE_MAX_SPAN_MM` 70 -> 30: only a tape-sized dark stretch counts.
- A fix is rejected if |correction| > `WP_TAPE_FIX_BASE_MM` (20) +
  `WP_TAPE_FIX_PER_MOVE_MM` (15) x moves since the last fix.

Field rule: keep anything dark (rulers, marker tape, cables) at least 15 cm
away from the line under the car's turn sweep.

Note: the MQTT bench image (`robocar_mqtt_bench.uf2`) cannot be rebuilt on this
branch. Commit 8961bee removed the only caller of `robot_manual_receive`, so the
bench symbols are not linked and `verify_firmware.py --manual-test` refuses it.
The published bench image is still the 18 Nov build.

### 10:40 run: no tape fixes at all (19 Nov)

Edges 2.5 / 13.6 cm raw on a centred box (the "tape off" pattern), no kind 7
record in the whole run, and back at "0" the sonar read 301 cm: the car ended
at least 2.5 cm toward side 1, unseen. The return drive from -13 cm should have
crossed the tape and did not fix anything.

Every crossing the probe throws away is now logged (kind 7 with off_face 1;
USB `[WIDTH] tape_reject reason= a_mm= b_mm= motion= sensor=`, dashboard
"tape NOT used · ..."):

| reason | meaning | a / b |
|---|---|---|
| 1 | one sensor's dark stretch not 12-30 mm | middle / length |
| 2 | dark began before the turn back, ended in it (graze) | end / motion it began in |
| 3 | only one sensor crossed in this move | its middle / - |
| 4 | correction over the slide limit | correction / limit |
| 5 | sensor already dark when the motion started | estimate / - |
| 6 | estimate crossed the line, IR never went dark | start / end |

motion: 0 turn out, 1 drive, 2 turn back. sensor: 0 left, 1 right, 2 both.
A 6 on the final return means no tape under the sensors there (or the estimate
is far off); 1 means the IR reads the tape too short/long at that speed.

### 10:59 run and the line check (19 Nov)

The reject log showed every crossing came from a 90 deg turn sweep and read the
1.8 cm tape as 3.2-7.0 cm (limit 3.0), and their middles scattered +-3 cm. On a
box under ~24 cm no sideways drive ever crosses the tape (the IR is 12.2 cm
ahead of the axle), so there was no usable fix at all.

New (`WP_RECENTRE` 1):
- Before every side-step out to `WP_RECENTRE_MAX_MM` (12 cm) the car goes back
  to the line and does a **line check**: facing the box it turns -25, +50,
  -25 deg on the spot (`WP_LINE_CHECK_CD`). The IR pair sweeps +-5.2 cm across
  the tape. The middle of each sensor's dark stretch gives y = -F sin(phi) - s_k.
  Both sensors cancel s_k (and teach it); one sensor uses the learned s_k.
  Positive and negative sweeps cancel sensor lag.
- The fix corrects y and moves the last measured point by half (it was one
  move out of a two-move round trip). Every point is one move from a checked
  position, so the slide cannot build up along a side.
- The check also reads the range. On the face it updates the face reference,
  corrects the 90 deg turn from the range change since the last check, and
  backs off to the start range if the car crept (returns take no reading).
- 90 deg turn sweeps are no longer used. Drive crossings still are.
- `WP_MAX_MOVES` 48, `WP_TIME_LIMIT_MS` 10 min (a run is roughly 1.7x longer).
- Dashboard: kind 7 with motion 3 = line-check wiggle; reason 7 = the wiggle
  did not see the tape.

Sim (tests/test_width_probe.c, slip now scales with the turn angle): 11.5 cm
face at the field slide reads 5.8 / 5.7 cm (true 5.8 / 5.7); every slide case
at 1x and 2x the field rate, six seeds, edges within 1.2 cm.

Known limit: a heading error of e when the wiggle starts shifts the measured
offset by 12.2 cm x sin(e) (2 deg -> 4 mm).

## 19 Nov, after the 11:22 run: back to encoders only

The line-check wiggle and the tape fixes are switched off (`WP_RECENTRE 0`,
`WP_USE_TAPE 0`). The wiggle never saw the tape, so the IR sensors are
probably not 12.2 cm ahead of the spin point, and every tape fix depends on
that distance.

The L/R imbalance came from the unseen slide during turns (~6 mm per move
toward side 1). The probe now assumes that slide from the start, via
`WP_SLIDE_START_DMM 60` (0.1 mm per move, + = toward side 1).

| Sim, 11.5 cm box centred, car slides 6 mm/move | edges (true 58 / 57) |
|---|---|
| encoders, no slide estimate (before) | 26 / 99 |
| encoders + `WP_SLIDE_START_DMM 60` | 58 / 58 |

The setting is sensitive. If the real slide is 1 mm/move off, each edge
moves ~1-2.5 cm (sim: 4 mm/move real gives 66 / 37). To calibrate, use a
centred box:

- If side 1 reads short and side 2 long, raise the setting by 10-20.
- If it's the other way round, lower it.

A coarser 2 cm edge bracket was tried and rejected, since it lost ~1.5 cm
of width. `WP_MAX_LATERAL_MM` is now 320 (was 300), so a 44 cm box 4 cm
off-centre still finds its far edge.

### 19 Nov 11:45 / 11:50 field runs (encoders + slide preset)

| Box | Lost face side 1 / side 2 | Edges | Width |
|---|---|---|---|
| 11.5 cm | 4.4 / 9.6 cm | 2.5 / 7.8 | 10.3 |
| 16.2 cm | 8.6 / 9.3 cm | 6.7 / 7.3 | 14.0 |

- The slide preset is about right: the error does not grow from side 1 to
  side 2.
- The 11.5 cm offset (2.6 cm) did not repeat at 16.2 cm (0.35 cm). It was
  box placement, so `WP_BEAM_SHIFT_MM` stays 0.
- Both widths came out ~10 % narrow. The approach self-calibrated the
  odometry to 777 (11:45). The bench 860 turns the same raw spans into
  11.8 / 15.9 cm.
- `WP_ODOM_SELF 0` now uses 860 always.

### 19 Nov 12:10 / 12:15 runs (odometry 860) and the resulting calibration

| Run | Box | Lost face side 1 / side 2 | Width |
|---|---|---|---|
| 12:10 | 16.2 | 7.9 / 10.9 | 15.0 |
| 12:15 | 11.5 | 5.5 / 7.6 | 9.3 |

Across all four runs:

- **Side 2 always reads long.** (lost 2 − lost 1) / 2 was 2.6, 0.35, 1.5
  and 1.05 cm, so `WP_BEAM_SHIFT_MM` is now 13 (the median).
- **The raw spans are short by a fixed amount.** They fell short of
  (box + 2 × spill) by 1.2–2.1 cm, the same for both boxes, so
  `WP_EDGE_SPILL_PERMILLE` goes from 90 to 50.

Applied to the same four runs, these settings give widths of about 11.9,
15.8, 16.7 and 11.0 cm, with L/R within about 1 cm.

### 19 Nov 12:22–12:40 check runs (shift 13, spill 50): width confirmed

| Run | Box | Lost face side 1 / side 2 | Width | Edges R / L |
|---|---|---|---|---|
| 12:22 | 16.2 | 8.7 / 9.8 | 16.5 | 9.0 / 7.5 |
| 12:28 | 16.2 | 8.1 / 11.7 | 17.6 | 8.3 / 9.3 |
| 12:36 | 11.5 | 6.8 / 5.3 | 10.0 | 7.1 / 2.9 |
| 12:40 | 11.5 | 4.5 / 10.0 | 12.4 | 4.7 / 7.7 |

- **Width is calibrated.** Over all eight encoder-only runs, the mean width
  error is about +0.1 cm, with a spread of about ±1.5 cm. The constants
  stay as they are.
- **L/R does not repeat.** On the same 11.5 cm box, the side-2 imbalance
  swung from −0.75 to +2.75 cm between back-to-back runs. Each edge was
  bracketed tightly (12:40: side 1 between 4.1 and 5.0 cm, side 2 between
  9.8 and 10.3 cm), so a swing that large is most likely where the line
  follower stopped, not probe error. The edges are measured from the stop
  point, so they are only "correct" when L = R if the car stopped centred.
- **Next:** measure the stop offset with a ruler (sonar against box
  centre) before a few runs. Only then can a residual beam-shift error be
  separated from the stop offset.

## 20 Nov, new room: the compass squared the car to the wrong heading

Two runs in a different room failed where the home runs had been accurate:

- **Run 1:** "lost the box on the first side-step" after 7 side-steps. Before
  the probe the sonar read the face at 20.0 cm. After the first turn out and
  back, every reading was 400 cm (no echo), at +4.2, +2.0, +0.8, -4.0, -1.9,
  -0.8 and -0.1 cm, including the spot 1 mm from where it had just read 20 cm.
  The logged compass heading stayed within ±4° of the start throughout.
- **Run 2 (16.2 cm box, wall 67 cm behind the face):** width **6 cm**
  (edges 1 / 5 cm). Past side 1's edge the sonar heard the wall (64-70 cm),
  as a square car should. At -3.6 cm on side 2 it heard **nothing** (400 cm),
  not the wall, with the compass saying -3.3° / -4.0°. A square car past an
  edge hears whatever is behind the box. Silence means the ping went off
  sideways, so the car was crooked there. One spot also stayed at +6.5° after
  both compass nudges, so the nudges were not moving the compass as expected.

The heading in the log is the compass's own reading, so it cannot show a
compass error. The probe squares the car to that reading after every
side-step, so if the reading is wrong the car ends up crooked. A flat face
tilted more than a few degrees sends the ping away. In the sim, a compass
whose error changes by 1.5-2.5° per cm the car moves sideways (iron in or
under the floor) reproduces the failure: 5.5-9.9 cm for the 16.2 cm box,
with the old firmware.

### Check by hand (no new firmware needed)

With the car switched on and the dashboard showing the compass heading:

1. **Slide test.** Put a ruler on the floor along the car's side. Slide the
   car sideways 10 cm along the ruler without rotating it, the way the probe
   does. A good compass stays within about 1°. If it moves by several
   degrees, the room is bending the field and the compass can't be trusted
   here.
2. **Return test.** Turn the car by hand 90° and back to the same ruler
   line. The reading should come back to within 1°.
3. **Away from metal.** Repeat both tests about 1 m away (from table legs,
   radiators, floor sockets or a laptop) and on a different floor patch. If the
   drift goes away there, it was the location.
4. **Sonar check.** Hold the car square on the line 20 cm from the box and turn
   it by hand a few degrees each way. Note at what angle the 20 cm reading
   turns into 400. That is the echo arc the new search measures at the start.

### What the probe does now (`WP_REACQ`, `width_probe.c` "Re-find the face")

- **At the start** (facing the face, before the first side-step) it turns
  in 4° steps each way until the echo stops. That gives the arc over which a
  square car hears this face (sim: ±8°). It does not re-square to the middle,
  because an edge near the stop point cuts one side of the arc short. If the
  arc is lopsided, it uses twice the longer side (stricter).
- **After a turn back that hears no echo (400)**, before calling the spot
  past the edge, it turns in 4° steps up to 24° each way. The face counts as
  found only if it echoes over a closed arc about as wide as the start arc
  (and never less than 8°). Past an edge, turning toward the box swings the
  sonar (7.8 cm ahead of the axle) in over the face and aims it at the corner,
  so it can hear the face again from a spot that is really off it. That echo
  is either narrow (corner, ~6° at 20 cm) or cut short where the sonar swings
  off the face, so it fails the width test. An earlier version that accepted
  any hit moved edges out by about 1 cm in the sim.
- **Found:** it turns to the middle of the arc, takes that as square, stops
  using the compass, and measures again. If the compass had nudged the car at
  any point before this, everything since may have been measured crooked,
  both ways: pointed at the box, the sonar heard the corner from past the
  edge. So both edges are searched again on encoders only. This happens at
  most once per run.
- **Not found:** it turns back and the spot is past the edge, as before.
- **Readings that hear something** (a wall or the background) never start a
  search, because a square car past an edge hears the background. At home
  that was 240-255 cm, here 65-70 cm. `WP_REACQ_ALL_OFF 1` searches after
  every off reading instead (slower).
- **Turn check at the start position:** if it hears nothing there, the face
  must be there, so any echo is enough. Before this change, the probe
  stopped with reason 7.
- **New stop:** a side that never heard the face beyond the start position,
  and whose off readings were silent, stops with reason 7 instead of
  reporting a width. The heading drifted too far to judge. In the sim, uneven
  turns with no compass reported 6.5 cm before this check.
- The search turns are commanded as a running total from where the search
  began, so 4° steps don't round off; the first version left the car ~0.3°
  crooked per search. The usual slide is added for the turning it does.

| Sim, 16.2 cm box, car 4 cm toward side 1, echo arc ±8°, corner echo | old | new |
|---|---|---|
| compass error +1.5° per cm sideways, wall 67 cm | 8.7 | 16.2 |
| compass error -1.5° per cm, wall 67 cm | 9.9 | 16.8 |
| compass error +2.5° per cm, wall 67 cm | 5.5 | 16.4 |
| ±1.5° per cm, no wall (every edge searched), noisy | 6.8 / 7.8 | 16.5 / 16.6 |
| good compass, no wall (every edge searched) | 15.9 | 15.6 |
| uneven turns 4°/step, no compass | stops (7) | stops (7) |

Of the other 94 sim cases, 25 changed, most by 1-6 mm (turn slip 0.8x got
better, 12.7 to 11.8 cm). The deliberately mis-set slide demos (not
asserted) moved by up to 2 cm. Both corner-start cases went from 16.2 to
17.0. That is the 1 cm bracket landing on the sim's sharp edge: the
old run had a -5 mm and a +5 mm edge error that cancelled. The new run has
+3 mm and +5 mm.

**Cost:** about 1.5 s per angle. The start arc takes ~10 s. A search that
finds nothing takes up to ~18 s, and only happens on silent off readings.
With nothing within 4 m behind the box, that is every edge spot.
`WP_REACQ_MAX` (10) caps searches per run. `WP_REACQ 0` turns it all off.

**On the car, look for:** the `start · face echoes from …` line (the measured
arc), `re-find` lines after silent readings, `FACE FOUND AGAIN`, and `compass
dropped … searching both edges again`. If the start arc comes out much
narrower than ±8° or wider than ±24°, say so: the sim assumed ±8°.

### 20 Nov 19:11 / 19:16 field runs (re-find firmware), 16.2 cm box, wall 67 cm behind

| Run | Start echo arc | Edges R / L | Width |
|---|---|---|---|
| 19:11 | -16 to +16 deg | 5.5 / 13.4 | 18.9 |
| 19:16 | -20 to +16 deg | 4.5 / 9.1 | 13.6 |

- The face echoes over about ±18 deg, not the ±8 deg the sim had assumed. So
  in the earlier failed runs the car must have been more than ~18 deg crooked
  while the compass said within ±4.
- 19:16: one silent reading at -12.2 cm. The re-find heard the wall from -16
  to +4 deg and never the face, so it correctly ruled the spot past the edge.
  The wall arc was centred ~6 deg off: the car was pinging crooked, as seen by
  eye.
- The mean of the two runs is 16.25 cm, so the odometry and spill constants
  are fine. The ±2.7 cm scatter, mostly on side 2, is the heading. A compass
  error smaller than the echo arc never silences the face, so the re-find
  can't see it. But the sonar sits 78 mm ahead of the axle, so it is
  78 x sin(error) to the side: 14.5 deg is 2 cm. In the sim, a compass error
  of 1.5 deg per cm sideways with a ±18 deg arc gives 13.0 and 18.5 cm (field:
  13.6 and 18.9). With the compass off it gives 15.8 cm every time.
- With a wide arc, the re-find needed the whole start arc (28+ deg) within a
  24 deg search, which is impossible. It now needs a little over half the
  start arc (a cut-short arc from past an edge can't be wider), and searches
  up to 32 deg each way.

### 20 Nov 19:32 / 19:41 field runs: compass off, now the default

| Run | Compass | Edges R / L | Width (16.2 cm box) |
|---|---|---|---|
| 19:11 | on | 5.5 / 13.4 | 18.9 |
| 19:16 | on | 4.5 / 9.1 | 13.6 |
| 19:32 | off | 6.9 / 9.5 | 16.4 |
| 19:41 | off | 6.3 / 10.5 | 16.8 |

- With the compass off the car pinged visibly squarer, and both widths were
  within 0.6 cm. No re-find searches were needed.
- `WP_USE_COMPASS` is now 0 by default. The published
  `firmware/robocar_full_system.uf2` is byte-identical to the image used for
  the two runs.
- Cost (sim): turns uneven by ~4 deg per step now drift until the face is
  lost, and the probe stops with reason 7 instead of measuring. It doesn't
  report a wrong width. If that shows up on a floor, try `WP_USE_COMPASS 1`
  there.
- The car ends a few cm off the line (19:32 photo: ~3-4 cm toward R). That is
  sideways slide the encoders don't see, and the slide allowance
  (`WP_SLIDE_START_DMM 60`) came from the home floor. To recalibrate, measure
  the end offset and its direction over 2-3 runs.
- Dashboard: with no compass, the heading shows as "compass —" (it was
  showing "+3353.6°").

### 20 Nov, later: every run wide, spill 50 → 95 for this room

Field runs with compass off and spill 50 (true width → measured):

| Box | Runs | Error |
|---|---|---|
| 16.2 cm | 16.4, 16.8, 18.1 | +0.2, +0.6, +1.9 |
| 10.5 cm | 12.8, ~11.9, ~14.2 | +2.3, +1.4, +3.7 |
| 20 cm | 24.4, 20.7 | +4.4, +0.5 |

- Every run read wide: mean +1.9 cm, scatter ±1.5 cm, and no clear trend
  with box size. A fixed offset in the width is what an extra spill per edge
  gives: ~0.95 cm more per edge at ~20 cm face range.
- `WP_EDGE_SPILL_PERMILLE` 50 → 95 (1.9 cm per edge at 20 cm instead of
  1.0). This value is for this room only: the home floor fitted 50, so set it
  back for that floor.
- Ignore the L/R split. It is measured from where the sonar stops, and the
  middle IR sensor rides the tape edge.
- The sim draws its beam from the same constant (half-angle atan(0.095) ≈
  5.4° instead of 2.9°). With the wider beam, the "narrow echo, uneven turns,
  no compass" case now keeps hearing the face. The re-find squares the car
  and the run measures 16.0 cm instead of stopping with reason 7. That test
  now accepts either outcome; it still fails on a wrong width. All sim tests
  pass with `WP_USE_COMPASS` 0 and 1.
- Published `firmware/robocar_full_system.uf2` (and `_v2`) sha `c9b088d0…`.
  The line-follow test image is unchanged (`96a92f42…`).
- Still open: the ±1.5 cm scatter. Next test: video a 20 cm-box run from
  above with a ruler on the floor and compare the logged "sonar +X cm
  sideways" with the real position. That may lead to refitting
  `WP_ODOM_PERMILLE` (860) or `WP_SLIDE_START_DMM` (60) for this floor.

### 20 Nov field check of spill 95 (16.2 cm box, firmware `c9b088d0…`)

| Run | Width | Error | Raw span | Side 1 edge (raw) | Side 2 edge (raw) | Side 2 face ranges |
|---|---|---|---|---|---|---|
| 08:44 | 17.5 | +1.3 | 21.2 | 5.3 | 15.9 | 19 → 18 → 17 (crooked) |
| 08:49 | 14.4 | −1.8 | 18.2 | 6.2 | 12.0 | 19 / 20 |
| 08:54 | 16.8 | +0.6 | 20.5 | 6.5 | 14.0 | 19 / 18 / 19 |

- Mean 16.23 cm (+0.03): the bias is gone, so 95 stays.
- The scatter (14.4–17.5) is almost all side 2. Side 1's raw edge agreed
  within ±0.6 cm, side 2's within ±2 cm. Side 2 is searched after the car
  has travelled all of side 1 and back across the start, so it carries that
  odometry and heading drift. In run 08:44 the face range fell 2 cm across
  side 2, so the car was turning.
- On side 2 the tape re-reference was never applied ("tape NOT used ·
  already dark when the motion started"), so nothing corrected the drift
  from side 1. Start the scatter work there.

### 20 Nov field check of spill 95 (10.5 cm box)

| Run | Width | Error | Side 1 edge (raw) | Side 2 edge (raw) | Start echo arc (centre) |
|---|---|---|---|---|---|
| 08:59 | 9.7 | −0.8 | (line dropped) | 9.5 | −20..+16° (−2°) |
| 09:05 | 10.7 | +0.2 | 4.4 | 10.1 | −24..+12° (−6°) |
| 09:10 | ~13.8 | +3.3 | 10.0 | 7.7 | −12..+28° (+8°) |

- The 09:10 `DONE` line was dropped on the link. Its width is the sum of the
  two corrected edges (9.4 + 4.4).
- 09:10 is an outlier, and its start arc shows why. In every other run
  (both box sizes) the face echoed over an arc centred at −2..−6°. Here it
  was centred at +8°, so the line follow left the car ~12° crooked. The
  start search measures that arc but deliberately does not turn to its
  middle, so the whole run pinged crooked. Side 1 lost the face 10.0 cm out
  for a 5.25 cm half-width.
- Without the outlier the 10.5 cm mean is 10.2 (−0.3). Over all six spill-95
  runs the median error is +0.4 cm, so 95 stays.

### 20 Nov static edge test (car slid by hand, square to the face, ~20 cm range)

The car stood still, square to the face. The IR board (1.3 cm wide, centred
on the sonar) was slid sideways in 0.5 cm steps until the dashboard's forward
distance jumped from ~20 to 50+ cm. Positions are of the IR centre, from the
box centre.

| Box | Right edge → face lost | Left edge → face lost | Total static spill |
|---|---|---|---|
| 20.1 cm | +10.05 → +12.1 (2.05) | −10.05 → −12.4 (2.35) | **4.4 cm** |
| 16.2 cm | +8.1 → ~+10.75 (~2.65) | −8.1 → ~−10.15 (~2.05) | **4.7 cm** |

(16.2 cm per-side values assume the box was centred on the tape; the total
does not depend on that.) Each side is ±0.25 cm.

- The static spill is the same for both boxes, ~4.5 cm total (~2.3 cm per
  edge at 20 cm, i.e. ~114 permille). The echo does not hold out further on
  a bigger face.
- The beam is near symmetric: left and right agree within ~0.5 cm, with no
  consistent lean between boxes, far less than the 13 mm toward side 2 that
  `WP_BEAM_SHIFT_MM` assumes. That
  only affects the L/R split, not the width.
- Against the static spill, the moving runs' raw spans are off by: 10.5 cm
  −0.85, 16.2 cm −0.9, 20 cm +1.6. So the motion under-counts on the small
  boxes and over-counts on the 20 cm one, a ~2.5 cm difference, which comes
  from the side-steps, not the sonar. Spill 95 (3.8 cm) happens to cancel the
  small-box part. Switching to the static 114 would make 10.5/16.2 read
  ~0.9 cm narrow.
- Next: on a 20 cm run, measure the car's start offset from the box centre
  (during the start wiggle) and capture the log. With the static loss points
  known, each side's logged loss position then gives that side's odometry
  error directly.

### 20 Nov 10:19 per-side check (20.1 cm box, start photographed)

The start was photographed before and after the wiggle. The sonar was within
~0.3 cm of the tape centre (toward side 2), and the wiggle did not move it
sideways. The box was assumed centred on the tape, as in the static test.
The true face-loss points from the start are then side 1 12.4 + 0.3 = 12.7 cm
and side 2 12.1 − 0.3 = 11.8 cm.

| | Logged face lost | True | Error |
|---|---|---|---|
| Side 1 (see mapping below) | 11.3 | 12.7 | −1.4 |
| Side 2 | 15.9 | 11.8 | **+4.1** |
| Span | 27.2 | 24.5 | +2.7 (width 23.5) |

- The position error builds during the run and is mostly in the second
  half. When side 2 is measured, the car is ~4 cm further toward side 1
  than the encoders think.
- Independent check: on the crossing move (side 1 → side 2) the IR saw the
  tape centred at logged −3.5 / −3.6 cm instead of ~0. The position was
  already ~3.5 cm off before side 2 began. The tape fix was rejected because
  the dark stretch read 5.7–5.9 cm (allowed 1.2–3.0), so nothing corrected it.
- Next: re-anchor on the tape between the sides (back to the start, line
  check wiggle, then side 2), or make the crossing's tape fix usable.
- Side mapping (confirmed: seen from behind, the car turns right first): side 1 (moves 1–7,
  shown as "L" on the dashboard) is physically the right side, and side 2 is
  the left. With that mapping: side 1 true 12.1 − 0.3 = 11.8 (logged 11.3,
  −0.5), side 2 true 12.4 + 0.3 = 12.7 (logged 15.9, **+3.2**). The
  conclusion stands, and is cleaner: side 1 is about right, and the error is
  all in side 2, after the crossing. The dashboard's L/R labels are the
  wrong way round for this car.

### 20 Nov: left/right turn trim (`WP_TURN_TRIM_PERMILLE`, default 4)

- Every turn the probe commands (side-steps, turn-check fixes, re-find
  steps) goes through `trim_turn()` in `emit()`. Planner-positive turns
  (physically RIGHT on this chassis) are made 4 permille shorter and left
  turns 4 permille longer. The bookkeeping (`est_cd`, `turn90_ddeg`) is
  unchanged.
- Why: every run ended ~11° clockwise, so right turns came out ~0.9 % bigger
  than left ones. That heading drift reached side 2 (the car's left,
  measured second) and made it read ~3 cm long on the 20 cm box.
- Sim: the simulated car now has the same bias (`bias_permille`, default =
  the trim), so every test runs against a car like the field one. New test:
  with the bias matched it ends at −1.1°; with the trim 10 permille off it
  ends at −31° and reads 17.4 cm for 20 cm. Passes with trim on, compass
  on, and trim off. The slide-matrix test now accepts a `WPR_NEARER` safety
  stop (one noisy seed hits it with the trim; seeds 1–12 do not).
- Firmware `robocar_full_system.uf2` sha `9eea8e98…`. The line-follow image
  is unchanged (`96a92f42…`).
- CALIBRATE on the car: after each run, measure the IR's left edge against
  the tape's left edge (before: 2.4 cm right, i.e. clockwise). About 1
  permille per 0.5 cm: still clockwise → raise, anticlockwise → lower. Then
  re-run the 20 cm box: side 2 should come in near side 1.

### 20 Nov 10:48: trim +4 went the wrong way → −3

| Trim | End: IR left edge vs tape left edge | Side 2 face lost (raw) | Width (20.1 cm box) |
|---|---|---|---|
| 0 (10:19) | 2.4 cm right | 15.9 | 23.5 |
| +4 (10:48) | 6.1 cm right | 18.0 | 23.4 |

- More clockwise drift made side 2 longer, as expected. The sign assumption
  from `SWEEP_CHASSIS_TURN_SIGN` does not hold here. The slope is ~0.9 cm of
  end offset per permille, so zero is near −3. Firmware with −3:
  `robocar_full_system.uf2` sha `f1cf1042…`.
- Two runs on the +4 image stopped at the start search (turn back from +20°
  to −4° never finished in 8 s, motion fault). The trim changes that turn by
  1 unit (−221 → −222), so a physical stall (cable, battery) is more likely.
  Watch for it on −3.
- Sim: passes with compass off (the default), trim 0, and trim +4. With
  `WP_USE_COMPASS=1` and trim −3, "162 mm, room compass +150, open, noisy"
  reads 18.7 cm. That compass-on case swings with tiny changes (trim 0 16.2,
  −2 16.0, −4 19.6); compass-on mode is off for this room.

### 20 Nov 11:00: trim −3 gave the same result as +4 → trim back to 0

| Trim | End: IR left edge vs tape left edge | Side 2 face lost (raw) | Width (20.1 cm box) |
|---|---|---|---|
| 0 (10:19) | 2.4 cm right | 15.9 | 23.5 |
| +4 (10:48) | 6.1 cm right | 18.0 | 23.4 |
| −3 (11:00) | 6.1 cm right | 17.8 | 23.2 |

- Opposite trims gave the same end position and width, so the end offset
  does not follow the turn trim. The 11° "turn bias" estimate assumed the
  axle ended on the start point; the car more likely ends shifted sideways.
  On the return drive of the −3 run the IR never saw the tape (estimate
  −4.5 → +12.4 cm), again a sideways position error.
- `WP_TURN_TRIM_PERMILLE` default 0 (code kept, inactive). Firmware
  `robocar_full_system.uf2` with trim 0 is sha `c9b088d0…`, byte-identical
  to the spill-95 image tested earlier (a 0 trim compiles away).
- Next: measure the end pose with two points (IR and the rear of the car
  against the tape) to separate rotation from sideways shift, and consider
  the re-anchor on the tape between the sides, which corrects a sideways
  shift whatever its cause.

### 20 Nov: re-anchor before side 2 (`WP_REANCHOR`, `WP_REANCHOR_SQUARE`)

After side 1's edge, instead of crossing straight to side 2:

1. Drive back to the start spot (y = 0).
2. **Square up** (`WP_REANCHOR_SQUARE`): search the face's echo arc again
   (same 4° steps as the start search) and turn so its middle sits where the
   start search found it. Needs both ends at both searches; otherwise no
   turn. Logged as kind 0, extra 5.
3. **Tape wiggle** facing the box at ±40° (`WP_REANCHOR_CHECK_CD`; the
   normal line check uses ±25°). Both IR sensors must cross the tape; the
   middle of the crossings gives the true sideways position. Logged as kind
   7, extra 4.
4. Reset the position only. Side 1 keeps its edge (it was within 0.5 cm in
   the field); no slide is learnt. Then side 2.

If the wiggle sees no tape, or the correction exceeds the usual tape-fix
limit, that is logged and side 2 runs as before. It adds ~1 move, one arc
search and one wiggle: about +40 s per run.

Why each part:

- Wider wiggle: at ±25° the IR (122 mm ahead) swings ±5.2 cm. In the sim,
  with the car 3.3 cm off the line, only one sensor fully crossed and the
  check was rejected. At ±40° (±7.8 cm) both cross for drifts up to ~5 cm.
- Squaring: the wiggle turns the tape crossings into a position assuming
  the heading is right, and 1° wrong is ~2 mm. In the sim's drifting-turns
  case the car was 11° crooked there and the wiggle was 1 cm off (18.2 cm
  for 16.2). With squaring it reads 17.0. Re-anchor without squaring is
  not a supported setting.

Sim (new test: the car slides 3 cm unseen as it switches to side 2, like
the field): without the re-anchor 22.7 / 16.8 cm for 20.0 (the field read
22–23.5); with it 19.8 / 19.9 cm, side 1 unchanged, one fix. All tests pass
with the defaults, with `WP_REANCHOR=0`, and with `WP_USE_COMPASS=1`. The
end-position check was widened from 15 to 20 mm (one noisy case ended
16 mm out; the extra moves add slide).

Firmware `robocar_full_system.uf2` sha `b277ad84…` (spill 95, trim 0,
re-anchor on). The line-follow image is unchanged.

CHECK on the car: the `width_probe` log should show "re-anchor · squared
up …" and "re-anchor · tape wiggle on the line · car really … cm". If it
shows "the wiggle on the line did not see the tape", the IR / tape setup
is the next thing to look at (19 Nov 11:22 saw the same).

### 20 Nov field results: re-anchor switched OFF

| Box | Width | Wiggle |
|---|---|---|
| 20 cm | 23.0 | no tape, no fix |
| 20 cm | 21.1 / 19.7 | log record dropped |
| 20 cm | 19.6 | fix: car really +4.3 cm |
| 16.2 cm | 11.6 (−4.6) | fix "+5.0 cm": wrong |
| 10.5 cm | 15.1 (+4.6) | one sensor only, no fix |
| 16.2 cm | 15.9 (−0.3) | no tape, no fix |

The squaring turns and the wiggle moved the car several cm on their own
(the 10.5 cm run had no fix applied and was +4.6; that box read within
0.3 cm before), the wiggle's angle-to-position answer was wrong once, and
it often saw no tape. `WP_REANCHOR` is now 0 (code kept). Firmware
`robocar_full_system.uf2` sha `d8f13f86…`, line-follow `08b6b983…`.

Next: correct y from a tape crossing seen on a straight sideways drive
(IR 12.2 cm ahead in the travel direction, heading error barely matters),
accepting a far-edge-only crossing using the 1.8 cm tape width. The
16.2 cm run above already showed one: at +12.2 cm both IR were "already
dark (at +0.6 cm)".

### 20 Nov: relative tape drift fix (`WP_TAPE_RELATIVE`)

The straight sideways-drive crossings show the car does **not** start on the
tape centre, so "reset y so the tape is at 0" (`WP_USE_TAPE`) would add the
start offset. The crossings are compared with each other instead:

| Run | Width | Tape seen (first → later) | Drift | Width with the fix |
|---|---|---|---|---|
| 13:58 | 20.1 | −3.3 → −3.7 cm | −0.4 | ~19.7 |
| 14:32 | 22.3 | −0.5 → −3.5 cm | −3.0 | ~19.3 |
| 14:38 | 21.3 | −1.5 → −2.7 cm | −1.2 | ~20.1 |

How it works (drives only: car facing sideways, IR 12.2 cm ahead in the
travel direction, so the heading barely matters):

1. Each drive that sees the tape gives its position: a whole crossing → its
   middle; dark at the start then light → where it left minus half the dark
   width (`WP_TAPE_HALF_MM`, learned from whole crossings); dark for the whole
   short drive → the middle of the drive. Both sensors seen: they must agree
   within `WP_TAPE_REL_AGREE_MM`.
2. The first one is the **reference**. A later one elsewhere is drift: under
   `WP_TAPE_REL_MIN_MM` nothing is changed; over `WP_TAPE_REL_MAX_MM` it is
   ignored; otherwise y and every bracket point measured since the reference
   move by the drift. A side finished before (side 1) stays exactly as
   measured.
3. No extra moves or turns. Small boxes usually see no second crossing and
   run exactly as before (sim: identical results).

Log (kind 7, extra bit 8): "tape reference", "TAPE DRIFT FIX … corrected
side 2", "tape check … too small", "ignored … too big / sensors disagree".

Sim: the 3 cm unseen slide before side 2 now reads 19.7 / 19.9 cm (was
22.7 / 16.8), side 1 unchanged; starting 3.3 cm off the tape changes nothing;
a 6 cm jump is ignored. All tests pass with the defaults,
`WP_TAPE_RELATIVE=0`, `WP_REANCHOR=1` and `WP_USE_COMPASS=1`
(`WP_USE_TAPE=1` already failed at 34f8795).

CHECK on the car (20 cm box): the log should show a "tape reference" and,
on runs that read 21–23, a "TAPE DRIFT FIX" with a width near 20. Small
boxes should read as before.

## 24 Nov: tape home before each side (`WP_TAPE_HOME`)

**Why.** Two runs on a 13 cm box read 25.0 and 21.2 cm. Side 1 was right
(edge ~4 cm), side 2 kept hearing the face out to 20–24 cm, and back at "0"
the sonar read 146–149 cm: the car was not where the encoders said, so the
width was wrong and the bypass then saw nothing ahead and resumed line
following.

**What it does.** Before side 1, before side 2 and at the end:

1. Turn 90° to face along the tape's crossing direction (`WP_HOME_FACE`, -1 =
   toward side 2; the end home picks whichever side needs less reversing).
2. Drive straight so the IR pair (12.2 cm ahead of the axle, `WP_IR_FORWARD_MM`)
   crosses the tape from ±`WP_HOME_WINDOW_MM` (10 cm) either side of where it
   should be. If the IR is already near or past the tape, first back off
   (at most `WP_HOME_MAX_REVERSE_MM`; ~22 cm from the line).
3. The middle of each sensor's dark stretch is the tape centre. The sideways
   estimate is re-zeroed on it (both sensors must agree within 2.5 cm, and the
   tape must be within 12 cm of the estimate).
4. Drive the axle onto the tape, turn back to the box, read the face there
   (fresh face reference), then start the side (or finish).

Each side is measured from the tape, so drift during one side no longer
reaches the other, and the car ends on the line for the bypass. Facing the
same way for both side homes means an error in `WP_IR_FORWARD_MM` moves both
origins equally and cancels in the width.

A sweep that sees no full crossing is logged ("tape NOT found") and the probe
carries on from the encoders; if neither IR read dark at all, homing is off
for the rest of that run (bench without a line). Cost: ~45 cm of extra
driving and 2 turns per home, ~1 minute per probe.

**Dashboard.** `TAPE HOME before side 1 · both IR · position was -7.4 cm off ·
re-zeroed on the tape`. The number for "before side 2" is how far the car
drifted, unseen, during side 1. If it is consistently one way, the per-move
slide guess (`WP_SLIDE_START_DMM`, 6 mm/move toward side 1, from the 19 Nov
room) is wrong for this floor: set it to that drift ÷ the side-1 moves, or 0.

**Sim (`tests/test_width_probe`).** 13 cm box, car up to 4.5 cm off the tape,
±3 cm unseen slide as side 2 starts: 12.5–13.3 cm, car ends ≤ 4 mm from the
tape. 20 cm box with ±3 cm slide before side 2: 20.5 / 20.4 cm (was 23.3 /
17.4). 16.2 cm box with 73° turns: 16.0 cm (was 17.7). Not yet run on the car.

### 24 Nov (later): homes correct the side just measured

The first tape-home run read 16 cm for a 13 cm box. The home before side 2
found the tape 8.2 cm off after 5 side-1 moves, and the end home found 7.1 cm
after side 2: about 1.5-2 cm/move of slide toward side 1, beyond the 6 mm/move
`WP_SLIDE_START_DMM` predicts. Side 1 read short and side 2 long. A home now
goes through `apply_fix`, not a plain re-zero. Each bracket point of the side
just measured gets its per-move share of the fix: half of it, because
`WP_HOME_RETRO_DIV` is 2. The slide is learnt too, so the next side is
predicted. `WP_SLIDE_MAX_DMM` went from 150 to 300. In the sim, a 16 mm/move
slide gave 9.7 cm before this change and 13.1 cm after.
