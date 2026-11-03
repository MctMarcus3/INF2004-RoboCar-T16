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

## Later stationary ultrasonic target check

The next supplied log (boot 1507665319, uptime 78508–94659 ms) still contained
15 logged forward timeouts and no valid range. In the subsequent requested
stationary test with a broad flat box 40–60 cm ahead, the user answered
**"Shows roughly the correct distance."** This is a qualitative user observation
that the sensor responds with that target; no exact reference error, continuous
validity trace, moving test or electrical measurement was supplied. The older
timeouts alone do not establish a wiring or driver defect, and the successful
target check does not establish the cause of the earlier failures. The next
combined check uses the already-integrated full-system image, with its existing
range guards restored; see `docs/LINE_AND_ULTRASONIC_TEST.md`.
