# Diagnostic edge-focused sampling

## Scope and observed limit

The earlier production constraint kept HC-SR04 and the car stationary. The user
has since authorized wheel-based body turns to extend the scan. The new local
[body-scan profile](WIDTH_BODY_SCAN.md) is separate from this head-only change.
The manual body turns below were diagnostic controls without wheel commands.
The restricted frontal sweeps at about 50 cm and 100 cm both returned the box
throughout the available head travel. Neither brackets both boundaries, and
neither supports a physical-width number. The close video suggests about
25–30 degrees of deflection each way; that is an uncalibrated camera estimate.
The earlier wide trial was withdrawn after reported endpoint trouble. Keep
the restricted image in use pending mounting/clearance inspection.

The side-looking controls demonstrate that valid echoes and clean no-return
outcomes can be distinguished without a background wall:

* Right control: 6/13 returns, mask 127, transition between commands 90 and
  100. The old fine window sampled 120..140 instead of the transition.
* Left control: 9/13 returns, mask 896, the nearest group ends at command 90
  with repeated no returns at 100/110/120. The old fine window was 50..70.
* The left setup's forward range was intermittently valid when the sweep
  started. Magnetic headings and sensor translations were not independently
  calibrated. Do not stitch these scans into a precise physical width.

## Software improvement

On the assessment image's detailed stopped sweep, `obstacle_refinement_center()` selects the
midpoint of an observed transition beside the nearest group. It investigates
farther background or a typed clean no-return neighbour; fault/unknown zeros
and uniform all-return profiles do not invent a boundary. When both sides
have candidates, successive request sequences prefer alternate sides.

Before that fine sweep, the firmware now retries up to two missed grid
bearings in the same stopped scan. A bearing qualifies when it lies between
the selected foreground and a measured farther return. Each retry still
requires a median of three valid echoes. Unresolved readings stay unknown.
This adds at most two sampling stops and keeps the 18-position progress count
based on unique grid and fine positions.

The standard stopped sweep now settles for at least 400 ms after each angle
command before its first echo. Previous grid samples are cleared when a new
sweep starts. An age at 65535 ms has saturated and displays as 65.5 s or older.
For repeated 50 cm readings, watch the actual sensor head during a fresh sweep.
Compare an empty scene, a flat box 50 cm ahead, and the same box shifted
sideways. PWM readback confirms the register value. The head position and
the reflecting surface still need to be checked on the robot.

The MQTT bench uses the 13-position grid, then probes both possible edges
directly. It starts from the same side on every scan and alternates sides
when both have a candidate. It tries unsampled 5° midpoints inside the
hit-to-exterior bracket first, including when the grid already supports a
wider edge. The target remains anchored to the grid's nearest return.

If the nearby echoes reach 30°, the bench checks 35° and 45° on that
side. If they reach 150°, it checks 145° and 135°. When the grid has no
valid target, it checks 75° and 105° as a fallback. A nearer return at a
travel endpoint keeps that side open even if a probe just inside the
sweep sees the background. Move the object farther from the pivot or
clear nearby reflectors, then scan again if the edge remains open.

The head stays within 30°–150°, with at most 12 extra bearings. At a probe,
two batches independently require three valid echoes for a median. Two
medians must agree within 3 cm or 10% of the first median, whichever is
greater. An initial mixed batch can recover with a positive median. Clean
no-return requires five clean attempts in each batch. Disagreeing batches
remain ambiguous. The dashboard uses wider measured brackets when they
still have supporting evidence, and leaves unsupported sides unresolved.
It shows grid progress separately from completed probes in the existing
31-byte diagnostic. GP21 and the 30-second cap remain in effect. When
there is too little time for another probe, the firmware publishes the
evidence it has already acquired and recentres the head.

Clean no-return attempts are distinguished in the Ultrasonic log. Hover
each **Left edge** or **Right edge** row to see the supporting bearings.

For a repeatability check, keep Auto scan off and the robot disarmed. Place a
flat reference face square to the head with its face 20 cm from the servo
pivot, leaving space beyond both ends. Measure and enter the actual pivot
distance and width under **Calibrate → Ultrasonic → Object width**. Fit from one
completed stopped scan. Repeat several scans without refitting, then replace
the reference with a second measured width at the same distance. Record the
minimum and maximum estimate and count how many scans stay unresolved. The
desktop uses the measured distance and angular evidence, so 20 cm is the
reference setup for this check.

In the synthetic regression at 20 cm, nine scans of the 20 cm reference
estimated 19.9–20.9 cm. Nine scans of a separate 15 cm face estimated
15.8–16.5 cm with the same fit. Each tenth scan removed one side's exterior
evidence and stayed unresolved. The test uses an analytic flat face and
perturbed, centimetre-quantised readings. Repeatability and bias on the
physical robot still need to be measured.

The assessment image's five fine medians use 5-degree **command** steps
around a selected midpoint. An additional reading at 95° can halve the
90°–100° sampling bracket. Beam and head-angle calibration remain necessary
for physical width.

Edge samples do not replace the coarse nearest-return location. Mission
coarse/fine localisation is unchanged. Servo writes retain the restricted
1111..1777 us range, forward/startup 1444 us, one-second stopped settling,
stopped-only requests, lease expiry, and STOP handling. No body-turning
controller or motor command is added.

For scans using the five-bearing window, the desktop merges the full grid
with newer fine observations. A fine miss
replaces an older hit in the mixed analysis. When both grid edges were measured
in the same stopped sweep and the informative fine readings agree with them,
the dashboard can retain the wider estimate under **Original grid**. A
conflicting fine hit or repeated no-return result suppresses that fallback.
Tentative open-space edges still require two adjacent typed no-return readings.
Beam and angle calibration remain necessary for physical width.

There is no wire-layout change. Reopen the updated dashboard to consume fine
data in detailed width analysis. The image is prepared for later use; it does
not resolve the missing frontal boundaries or justify expanding head travel.

## Build and verification

```sh
SERVO_RESTRICTED_TRIAL=1 bash tools/build_width_estimation.sh robocar_width_edge_focus
telemetry_gui/.venv/bin/python tools/verify_firmware.py \
  --elf build_make/robocar_width_edge_focus.elf \
  --uf2 build_make/robocar_width_edge_focus.uf2 \
  --servo-restricted-trial --stopped-settle-ms 1000 --edge-focus \
  --output validation/width-edge-focus-firmware-manifest.json
```

Host tests use the recorded partial profiles, a bounded synthetic target,
uniform/unknown profiles, and the real acquisition task. They check selection,
unchanged nearest location and mission behaviour, STOP/ownership/settling, and
that a single visible boundary never becomes a full width. Desktop tests check
the narrowed bracket, typed no-return handling, and fine invalids replacing
older data. ELF/UF2 verification establishes binary/profile agreement, not
physical clearance or object-width accuracy.
