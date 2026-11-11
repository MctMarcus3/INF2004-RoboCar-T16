# Sideways width sweep (bench image)

## Why the head-only scan cannot measure width

Bench data (11.8 cm box at 20 and 30 cm, seven scans) showed the HC-SR04
returns the face's perpendicular distance at every head angle the servo can
reach. A flat face acts like a mirror: the echo comes from the point straight
in front of the sensor while the beam still covers it, about 20 degrees either
side, whatever the object width. Sliding the box 5 cm sideways did not move the
left drop-out (about 140-145 commanded degrees). The head sweep measures the
beam, not the box.

Sliding the box sideways in front of a stationary sensor does measure it. The
reading stays flat while the sensor is in front of the face, starts to rise
within 0.1-0.6 cm of the true edge, and changes to the background about
2-2.6 cm past it.

## What the bench image does

With `robocar_mqtt_bench.uf2`, **Scan while stopped** now moves the wheels:

1. Checks the robot is stopped, healthy, connected and has a forward echo
   between 15 and 80 cm. Otherwise it refuses (`NO RETURNS` / `ABORTED`).
2. Right edge: turns 30 degrees left, points the head to command 30 (about 19
   degrees right), and reverses at 6 cm/s while pinging every 60 ms. Wheel
   odometry tracks the sensor's sideways position. After two background echoes
   it stops, drives back (5 mm short) and turns square again.
3. Left edge: the mirror image, turning 30 degrees right with the head at 150
   (about 28 degrees left). A 40 degree turn lost the face echo early.
4. Recentres the head and publishes:
   - `apparent_width_cm`: right edge - left edge - echo tails (whole cm)
   - `right_clearance_cm` / `left_clearance_cm`: raw edge offsets in **mm**
     from the starting centre line, before the tail correction, sent as
     offset + 201 (0 = not found) so edges past the start line stay visible
   - `scan_status` COMPLETE (both edges), PARTIAL (one) or NO RETURNS, and
     `scan_targeted = 1` as the sweep marker

The face reading changes linearly with the sonar's forward position while the
robot backs away. Each ping is compared with a least-squares line through the
last 8 face readings (slope clamped to -1.3..-0.7, -1 when their span is short).
A ping is face if it is within -4/+1 cm of the line, **past-edge only if it
jumps 8 cm or more above it** (or a clean no-return), and ambiguous otherwise
(corner echo or jitter: never fed to the fit). An edge triggers on 2 past-edge
pings in a row or 3 of the last 5 (after 6 face pings). The edge is then placed
at the **corner onset** when there is one, otherwise at the jump:

- Corner onset: freeze the face level 32 pings before the trigger (physical
  slope, reading grows 1:1 with travel) and walk back; the onset is the earliest
  ping from which at least 80 % of 8 or more pings read 3.5 cm or more above it.
- Start-line guard: the sonar faced the box at the start (x = 0), so an edge
  less than 2 cm outward of the start line is a stray far echo; it is discarded
  and the pass continues.
- Width = right edge - left edge - 2 tails, tail = `SWEEP_TAIL_PERMILLE` (12, the
  hand-test onset value) of the range at each edge.

During a sweep the raw-echo `angle_deg` field carries the previous ping's
sensor lateral position (`90 + mm / 2`, with the decision in `attempt`), so
`tools/sweep_analyse.py --positions` shows where every logged ping was.

History (21 cm box, 12 Nov 2026, jump rule with a 110 per mille tail): 12, 21,
19 and 8 cm. Run 2's echo dropped out right at each edge (no corner zone, so the
fixed tail over-corrected); runs 3/4 had a 3-5 cm corner zone before the jump
(right); run 5 took a stray `25 -> 53, 52` pair 5 cm into the pass as the right
edge. Before that (11.8 cm box, 11 Nov): a 3 cm threshold fired on oblique jitter
and a loose slope clamp (-0.4) let the fitted line lose lock.

Because the background jump confirms an edge, **keep the background at least 8 cm (better 30 cm)
behind the face** and nothing within about 25 cm beside the box. The sweep's
odometry uses its own calibration (`SWEEP_ODOMETRY_PERMILLE` 860,
`SWEEP_TRACK_MM` 115). While a sweep runs, routine IMU and line diagnostics are
paused so every sonar ping reaches the dashboard log. The sweep reverses at most
56 cm per side and finishes within 45 s (about 30 s worst case in simulation).

Safety: GP21, STOP, link or broker loss, encoder or servo faults, a stalled or
blocked move, or the 45 s cap stop the wheels immediately and abort without a
width. It moves only away from the face and retraces short, so it never ends
nearer than it started. PWM caps are the manual-driving caps (35 / 30 %).
Auto scan is disabled in this image so the wheels never move unprompted.

The mission (`robocar_full_system.uf2`) and line-test images are unchanged in
behaviour: the sweep is compiled only into the bench image
(`ROBOT_WIDTH_SWEEP`, defaults to `ROBOT_MQTT_MANUAL_TEST`).

## Bench test

1. Flash `firmware/robocar_mqtt_bench.uf2`, reopen the dashboard and wait for
   live telemetry. Robot disarmed (STOP) and stopped, Auto scan off.
2. Put the robot on a flat floor with about 70 cm free behind it and 25 cm to
   each side. Place the box square and centred, 20-22 cm in front of the sonar
   (the tail was calibrated there), with the wall or background at least 30 cm
   behind the box.
3. Click **Scan while stopped**. Keep a hand near GP21.
4. Read **Estimated object width** and the raw right/left edge offsets in the
   width line. Repeat five times without moving the box.

## Current configuration and calibration (12 Nov 2026)

- Turns 12.5 deg commanded on both passes (about 15 deg): with the head at its
  ~19 deg limit the sonar points slightly away from the box, so the corner leaves
  the beam at the edge. At 30 deg (or about 20 deg) it pointed toward the box side
  and the edge read where the echo faded near 50 cm, whatever the box width.
- Heading hold while reversing (the car curved in reverse, rotating the left
  pass toward the box).
- Two-box calibration: published width = (geometric - `SWEEP_CAL_OFFSET_MM` 25)
  * 1000 / `SWEEP_CAL_SCALE_PERMILLE` 889, fitted to the 12.5 cm (13.6) and
  21.5 cm (21.6) means. To refit, take the mean geometric width of 5 re-centred
  scans of two known boxes A < B (published value with 1000 / 0) and set
  SCALE = 1000 * (gB - gA) / (B - A), OFFSET = gA - A * SCALE / 1000.
- Procedure: re-centre the box within 1 cm before every scan, sonar 19-21 cm
  away, wall at least 30 cm behind the box, about 90 cm free behind the robot,
  take the median of 5 scans. Reach is about +/-14 cm sideways.

## Recalibrating the tail

If the known box reads consistently high or low by E cm over five runs,
adjust `SWEEP_TAIL_PERMILLE` in `app_program/width_sweep.h`:
`new = 12 + E * 10000 / (2 * range_mm)`, where `range_mm` is the typical edge
range (about 470 mm when starting 22 cm from the box). Keep the same start
distance for calibration and assessment: the tail scales with range. Then check
a second box of a different width; if it is off by a different amount the error
is a scale (turn/odometry) error, not a tail. Then rebuild with
`tools/build_full_system.ps1 -ManualTest -Publish`.

Odometry geometry: `SWEEP_SENSOR_FORWARD_MM` (axle to sonar face, 78 mm) and
`ROBOT_TRACK_WIDTH_MM` (145 mm) also scale the result.

Chassis direction: on the bench robot a positive `MOTION_TURN` (the planner's
"left") rotates the car physically **right**. The first bench sweep on
11 Nov 2026 turned the body the same way as the head, never saw the face echo,
and timed out. `SWEEP_CHASSIS_TURN_SIGN` (-1) corrects the sweep's turns and
odometry heading. If the motor or encoder wiring is changed so that positive
turns go left, set it to 1. Check on the first sweep: with the head turned
right, the car must rotate **left**.

## Host tests

`tests/test_width_sweep.c` simulates the robot with the real motion planner and
the measured echo model: 24 faces (8-20 cm wide, offset up to 2.5 cm, 28 and 38
cm) return the true width at whole-cm resolution. It also checks injected echo
faults, GP21 and broker loss, no target and an over-wide face. The simulation
uses the same tail model the firmware assumes, so it checks motion, odometry and
edge logic, not the tail value. Physical accuracy needs the bench test above.
