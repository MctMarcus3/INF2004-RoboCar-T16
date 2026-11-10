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
last 8 face readings (slope clamped to -1.6..-0.4, -1 when their span is short),
so calibration error or a slight face tilt cannot make the reference drift.
Past the edge the box corner echoes 3-13 cm long, as a step or over a few pings,
and later the background jumps in. A ping is face if it is within -4/+1 cm of
the line, past-edge if 3 cm or more above it (or a clean no-return), and
ambiguous otherwise. A clearly nearer reading restarts the reference, because
the mirror echo is always the nearest. An edge needs 2 past-edge pings in a row
or 3 of the last 5 (after 6 face pings) and is placed at the first past-edge
ping of that triggering evidence, i.e. at the corner onset, not the later wall
jump. The sweep's odometry uses its own calibration (`SWEEP_ODOMETRY_PERMILLE`
860, `SWEEP_TRACK_MM` 115): a 300 mm hand push read +349/+347 mm, and the
measured track is 115 mm, not the configured 145. While a sweep runs, routine IMU and line diagnostics are
paused so every sonar ping reaches the dashboard log. The tail is 7.8 % of the face range, from the hand test (2.1/2.6 cm at
30 cm). Reach: faces up to about 20 cm wide when roughly centred. The sweep
reverses at most 48 cm per side and finishes within 45 s (about 24 s typical).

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
2. Put the robot on a flat floor with about 60 cm free behind it and 25 cm to
   each side. Place the box square and centred, 25-35 cm in front of the sonar.
3. Click **Scan while stopped**. Keep a hand near GP21.
4. Read **Estimated object width** and the raw right/left edge offsets in the
   width line. Repeat five times without moving the box.

## Recalibrating the tail

If the known box reads consistently high or low by E cm, adjust
`SWEEP_TAIL_PERMILLE` in `app_program/width_sweep.h`:
`new = 78 + E * 10000 / (2 * range_mm)`, where `range_mm` is the typical edge
range (about 450 mm for a box 30 cm away). Then rebuild with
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
