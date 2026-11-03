# User observation — 3 November 2026

The user reported that the robot moved, followed the line and stopped while
running the separate local line-test image. Their screenshot shows navigation
`LINE TEST DONE`, both IR sensors reading LINE / ON TRACK, zero wheel speeds and
targets, a safety hold, motor-stopped acknowledgement and encoder travel of
129 mm left / 117 mm right. MQTT and heartbeat were connected with no reported
missing telemetry or reboots in that screenshot.

The supplied log covers uptime 130629–146063 ms from boot 4001385348. All 248
parsed records are after the run: the navigation records are state 14 / running
false, and there is no recorded active-to-stopped transition. Consequently the
log does not establish the run duration or whether the timer, a transient line
loss, a local stop or another check ended it. Current ON TRACK does not prove
the line was never lost earlier.

This is user-reported hardware evidence of basic movement, short line tracking
and stopping. It does not verify tight turns, PID calibration, physical speed,
the five-second cutoff or complete-course navigation. All 14 logged sonar
pings timed out; ultrasonic sensing remains unresolved.

The screenshot also exposed a decoder display error: previously every navigation
value >=9 was classified as manual mode. The PC decoder now limits that
classification to states 9–11 and correctly labels line states 12–14. Actual
C-generated frames verify both the action text and non-manual classification;
the existing manual states retain their previous behaviour. No firmware wire
bits, motor control, UF2 contents or time limits change for this correction.
Reopen the matching dashboard; reflashing is unnecessary.
