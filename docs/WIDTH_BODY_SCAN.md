# Local body-turn acquisition

The user now authorizes left/right wheel turns to extend HC-SR04 coverage
(6 November 2026), replacing the earlier stationary-car production constraint.
The restricted servo span remains in force; the new mode keeps the head at
90 / 1444 us and turns the chassis instead of expanding servo travel.

## First physical step

Use **robocar_width_body_turn_coupled.uf2** for the short diagnostic. It uses
the coupled turn controller and a 35-percent cap. Two floor runs completed all
five positions and stopped; the operator confirmed a side-to-side turn and
return near the starting direction. The software's left/right sign remains
provisional because the observed order was reversed.

**robocar_width_body_scan_coupled.uf2** is the separate 31-position wider
diagnostic. Its flash contents were verified with the official picotool, but
the wider physical sweep and physical-width accuracy remain unvalidated.
Do not use earlier startup/floor trial images as the current controller.

Flash the short coupled image with the wheels raised for flashing.
Reopen the dashboard from this checkout. Before pressing GP20, verify live
BODY SCAN telemetry and mode 1 / WAIT status, stopped wheels, and an initial
forward return of at least 40 cm. The old image's GP20 starts autonomy; this
new image's GP20 starts only the local wheel test. Neither image auto-starts
on flash. Keep GP20 untouched until the current image/readiness is checked.

The short profile commands provisional encoder poses -10, -5, 0, +5, +10
degrees and returns near the initial encoder heading. The software yaw sign
uses the configured wheel labels; physical left/right remains provisional. Confirm
opposed wheel direction and bounded stops before an on-floor turn test, and
confirm actual right/left chassis rotation before the wider acquisition. Do
not interpret commanded degrees as physical calibration. Each image permits
one local run per boot; GP21 aborts. It accepts no remote movement/start/STOP
commands; the dashboard directs the operator to physical GP21.

The wider mode is a separate build, prepared for use after this short physical check:
-75 through +75 in 5-degree command steps, 31 filtered readings, then return.
## Earlier trial evidence

The first raised-wheel test of the original `body_turn_check` image aborted
after 2217 ms without recording any ray. The user saw neither wheel move and
confirmed battery connection and power ON. Encoders reported 13 mm left and
0 mm right; those counters do not prove visible wheel motion. That trial did
not validate chassis rotation or the wider profile.

The revised `body_turn_startup` image keeps all bounds but uses a minimum
proportional gain of 6 instead of the default 1 for this diagnostic alone. At
a stopped 4 cm/s target the first output is about 24 percent, rather than
4 percent while integral gain builds. The 25 percent cap is unchanged; this
is a candidate startup correction, not a measured motor deadband calibration.
The actual linked descriptor includes the minimum gain. The recorder now also
saves wheel-feedback diagnostic events, including commanded PWM. Those events
were not retained by the first recorder, so the original run's applied PWM
cannot be claimed as a measurement.

The revised 25-percent raised-wheel test completed all five rays in 7114 ms
and stopped, ending at left +1 mm/right -2 mm relative encoder travel. The
user corrected an initial "neither moved" reply to confirm both wheels moved
in opposite directions. This validates visible wheel movement with the encoder
sequence; raised-wheel motion does not validate chassis turn angles.

The subsequent battery-powered floor test started but aborted before its first
ray. The user reported wheels moving with little chassis turn. At the stall,
the recorded outputs were +25/-25 percent with both measured speeds zero;
travel stopped near left +11 mm/right -5 mm. The 25-percent ceiling is therefore
insufficient for this observed loaded turn. The next image is the separate
**`robocar_width_body_turn_floor.uf2`**, mode 1 with a 35-percent hard cap.
It retains the same short span, 4 cm/s targets, startup gain, encoder bounds,
settling, watchdogs, one-run latch and local STOP. That image's subsequent
floor trial also aborted, as described below. Do not proceed to the wider
range until the short floor test completes.

```sh
SERVO_RESTRICTED_TRIAL=1 BODY_SCAN=1 BODY_PWM_LIMIT=35 \
  bash tools/build_width_estimation.sh robocar_width_body_turn_floor
telemetry_gui/.venv/bin/python tools/verify_firmware.py \
  --elf build_make/robocar_width_body_turn_floor.elf \
  --uf2 build_make/robocar_width_body_turn_floor.uf2 \
  --body-scan 1 --body-pwm-limit 35 --servo-restricted-trial --stopped-settle-ms 1000 \
  --output validation/width-body-turn-floor-firmware-manifest.json
```

## Motion and acquisition contract

The 35-percent trial recorded left +13 mm/right -9 mm and aborted after
2321 ms. The left target had already become zero while the right remained
-4 cm/s and reached -35 percent PWM without further progress. The independent
wheel-completion rule stopped one drive before the turn was finished.

The replacement **`robocar_width_body_turn_coupled.uf2`** keeps the 35-percent
cap and stops both turn targets together when the differential encoder yaw
reaches its target. It requires movement from both wheels and rejects a leg
with excessive imbalance. It does not treat a dead-wheel pivot as success.
The initialized descriptor's final field is 1 for this controller; binary
verification requires `--body-coupled-turn`.

Two coupled short floor runs reported DONE with all five rays (11567 and
9468 ms), and stopped. The first ended at left +1/right +3 mm and the repeat
at +2/+4 mm relative encoder travel. During the repeat the user, standing
behind the car, observed left, then right, then back to the middle. That order
is opposite the software's sign labels. Record it as a direction-calibration
issue; do not silently reinterpret the signed wheel data or swap global motor
wiring based on it. Exact physical bearings and width remain unvalidated.

The next prepared image is **`robocar_width_body_scan_coupled.uf2`**: mode 2,
31 stopped positions over software -75..+75 degrees, at the same 35-percent
cap with the coupled controller. Mechanical chassis angles and translation
remain encoder-based estimates with the existing travel/imbalance limits.
The wider image has not yet run on the physical car. Use the same build and
verification commands below with `BODY_SCAN=2`, this distinct filename and
`--body-scan 2`. No sweep starts until local GP20.

```sh
SERVO_RESTRICTED_TRIAL=1 BODY_SCAN=1 BODY_PWM_LIMIT=35 \
  bash tools/build_width_estimation.sh robocar_width_body_turn_coupled
telemetry_gui/.venv/bin/python tools/verify_firmware.py \
  --elf build_make/robocar_width_body_turn_coupled.elf \
  --uf2 build_make/robocar_width_body_turn_coupled.uf2 \
  --body-scan 1 --body-pwm-limit 35 --body-coupled-turn \
  --servo-restricted-trial --stopped-settle-ms 1000 \
  --output validation/width-body-turn-coupled-firmware-manifest.json
```

* The wheel PID is capped at the selected 25 or 35 percent PWM, with speed targets no
  greater than 4 cm/s. Absolute differential-yaw targets use the initial encoder pose,
  calibrated encoder count scales and a **provisional 145 mm track width**.
  Both opposite turn targets remain active until the differential target is
  crossed within a 2 mm difference tolerance; they do not repeatedly reverse
  to chase quantization. Sample events retain actual wheel displacement.
  Return aims at the initial encoder heading; it does not assert that the
  initial chassis position is exactly restored.
* Each position requires the motor task's stopped acknowledgement and then
  another 500 ms stopped settling. Sampling never runs during commanded
  movement. A 3-valid-reading median is collected within at most 5 attempts;
  only five clean no-returns produce marker 401. Mixed faults remain unknown.
* Every ray includes run/index, target yaw, signed left/right displacement
  relative to the initial pose, magnetic heading, packed result and sample
  counts. Motion stays stopped until that ray is queued. Missing ray logging,
  sensor faults or a return closer than 30 cm abort the run.
* Local STOP, revoked ownership, network loss, stale control/IMU data,
  invalid encoders, servo-register faults and motion faults inhibit movement.
  Motion admission is checked again immediately before the actuator write.
  Both wheel positions are bounded to the nominal span arc plus 12 mm; their
  sum is limited to 30 mm. These are encoder-based limits, not measured swept
  chassis clearance or independent collision protection.
* A turn has an 8-second deadline and a 1.5-second no-progress deadline; the
  whole run has a 120-second limit. Excessive magnetic heading change is a
  secondary abort condition, not a calibrated turn controller. An abort stops
  in place; it does not attempt an automatic return through unknown space.
* Normal line-following navigation, head-only sweeps, USB servo holds, and Auto
  scan cannot own this profile. Sensor disable/IMU calibration still revoke
  motion. No physical width or navigation clearance is asserted from it.

## Pose and width accuracy

Use `(right_mm-left_mm)/track_mm` for **provisional** encoder yaw in radians,
not the target command or the servo's angle field. The sonar's midpoint also
travels around the axle during a body turn; the unknown axle-to-sensor offset
must be measured or fitted and independently checked before projecting a
physical width. Encoder scale, effective track width, floor slip and magnetic
bias need physical validation. The magnetic sensor is not a gyro.

After both target boundaries are visible, collect repeated scans at several
distances with known target widths to fit the beam response and mounting
geometry. Validate on another width/distance. A single 15 cm box must not be
used both to force a 15 cm result and claim independent accuracy. No background
wall is required. Missing observations cannot be fixed by changing the width
formula, and a full detection angle includes the sensor's beam spread.

`tools/capture_body_scan.py` is read-only. It subscribes to existing topics,
requires current-boot live Pico telemetry, ignores retained/replayed events,
and saves the typed rays and telemetry. It rejects incomplete/aborted runs and
reports encoder angles as provisional; `physical_width_valid` stays false.
The dashboard displays current body phase/progress/reason separately from the
fixed 13-position servo plot. It never relabels a body bearing as a servo angle.

```sh
SERVO_RESTRICTED_TRIAL=1 BODY_SCAN=1 bash tools/build_width_estimation.sh robocar_width_body_turn_startup
telemetry_gui/.venv/bin/python tools/verify_firmware.py \
  --elf build_make/robocar_width_body_turn_startup.elf \
  --uf2 build_make/robocar_width_body_turn_startup.uf2 \
  --body-scan 1 --servo-restricted-trial --stopped-settle-ms 1000 \
  --output validation/width-body-turn-startup-firmware-manifest.json
telemetry_gui/.venv/bin/python tools/capture_body_scan.py
```

Mode 2 uses `BODY_SCAN=2`, a distinct output name and `--body-scan 2` verification.
Software tests cover both profiles, time wrap, failed acquisition/logging,
ownership/STOP/control faults, real PID actuator caps including a STOP at the
commit boundary, and real debounced local-start dispatch. C/Python byte vectors
check diagnostic records 13/14 and navigation state 15. This evidence is from
synthetic hardware and the built binary, not physical turn/width validation.
