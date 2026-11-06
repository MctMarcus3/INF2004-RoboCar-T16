# Bounded servo pulse-span trial

## Current production constraint and next physical step

The user now authorizes wheel-based body turns while retaining HC-SR04,
replacing the earlier stationary-car constraint. The new bounded local
[body-turn scan](WIDTH_BODY_SCAN.md) keeps the servo centred and requires a
short physical wheel-turn check first. Earlier manual turns were diagnostics.
The restricted frontal scan at a measured 100 cm also returned all thirteen
rays (100..102 cm), with no typed no-return rays. More distance did not expose
both boundaries. Current width remains unresolved.

Keep the flashed restricted image and inspect head/bracket/wire clearance
before testing any broader pulse range. A contact point has not been identified
from the videos. See [edge-focused sampling](WIDTH_EDGE_FOCUS.md) for the
prepared, tested software improvement; it has not been flashed and cannot
recover unobserved frontal boundaries by itself.

## Wide trial withdrawn after reported endpoint contact, 6 November 2026

The user supplied `IMG_1821.MOV` and reported that the head reaches the extreme
ends and twitches. Extracted frames confirm substantial movement, but wiring
obscures the contact point and the clip does not establish exact bearings.
Do not repeat scans with either wide image (`servo_trial` or `servo_settle`).
The wide pulse span is unsuitable for continuing this mounting's tests.

The replacement is **`build_make/robocar_width_servo_restricted.uf2`**. It restores
the original scan pulses: commands 30/60/90/120/150 produce
1111/1277/1444/1611/1777 us. Every angle and direct-pulse write is hard-clamped
to **1111..1777 us**, including out-of-range inputs. Startup and forward both
use 1444 us. The 1000 ms stopped-position delay, stopped-only USB holds,
45-second hold expiry and STOP cancellation remain enabled. The default and
previous wide profiles retain separate IDs; the rollback is profile 2.

These limits reduce commanded travel; they are not verified mechanical end
limits. First confirm that the narrower head positions move freely before
another sweep. Do not force the shaft or fit geometry from the old wide scans.
If movement is still irregular within this span, stop and investigate cable
strain, supply stability, and whether the servo provides position control.
Width accuracy is not established by this rollback.

After flashing profile 2, read-only `ROBOSERVO` confirmed the exact restricted
descriptor and 1000 ms settling delay. Brief 30 and 150 holds were individually
released after two seconds. The user corrected an initial negative selection
for the right hold, reporting movement without contact, and explicitly reported
the left hold steady with no contact or buzzing. The first full stopped sweep
was also reported to progress steadily and return to centre. It took 20489 ms
and returned `[52,51,51,51,50,50,50,50,50,51,51,51,52]` (all thirteen valid;
no-return mask zero). Both target boundaries remain unobserved, so width is
still unresolved. These observations do not measure the actual head bearings.

The subsequent close video `IMG_1823.MOV` recorded the known restricted
30 → release/90 → 150 → release/90 sequence. It supports an approximate
25–30 degree deflection either side of forward, rather than the 60 degrees
implied by the command labels. This is a camera estimate (the view is oblique
and has no calibrated projection); it is not a verified three-point angle
calibration. No measured geometry profile has been applied from the clip.

`tools/capture_heading_sonar.py` provides the next diagnostic without changing
servo travel or firmware. It subscribes to the existing telemetry/heartbeat
topics and records the magnetic heading and forward range while the operator
turns the entire car by hand. It sends no robot commands and reports no width.
Keep the head centred, DISARMED, Auto scan OFF, and the sensor midpoint as
close as possible to one fixed floor location. Pause between small hand turns
to reduce heading-filter and range-median lag. Translation and magnetic bias
remain unmeasured; this capture first checks whether a wider field brackets
the target. Invalid live ranges remain **unknown**, not clear space or typed
no-return edges. Further echo-status checks and independent dimensions are
needed before any accuracy claim.

```sh
telemetry_gui/.venv/bin/python tools/capture_heading_sonar.py --seconds 60
```

The recorder rejects simulator/stale-heading data and non-centred/active-scan
or motor-active poses. It ignores retained/old packets, stops on a reboot or
telemetry loss, and handles heading wraparound. A stationary eight-second
probe collected 36 usable samples with heading 123.98..124.67 degrees and
forward range 49..50 cm. That demonstrates reception/repeatability only, not
absolute heading accuracy. A first probe correctly reported a telemetry gap;
its failure record is retained separately in the local runtime data.

```sh
SERVO_RESTRICTED_TRIAL=1 bash tools/build_width_estimation.sh robocar_width_servo_restricted
telemetry_gui/.venv/bin/python tools/verify_firmware.py \
  --elf build_make/robocar_width_servo_restricted.elf \
  --uf2 build_make/robocar_width_servo_restricted.uf2 \
  --servo-restricted-trial --stopped-settle-ms 1000 \
  --output validation/width-servo-restricted-firmware-manifest.json
```

The build rejects simultaneous wide/restricted flags and records both in its
object profile stamp. The host MMIO test checks exact outputs, initialization,
all-input clamps and faults. Verification reads profile 2 and the settling
descriptor from the actual ELF and checks every UF2 byte against that ELF.

## Follow-up: settled acquisition

The first wide trial was flashed and both held endpoints were reported to move
freely and point beside the box. Its actual telemetry confirmed 778/2110 us
endpoint pulses and the unchanged 1444 us centre. The next box sweep returned
`[53,52,53,51,50,50,50,50,51,52,0,0,0]`: left exterior slots 130/140/150 had
clean no returns, while the right edge remained unbounded.

With the head centred, the user then turned the whole car about 60 degrees to
its right, box unchanged. Fresh live telemetry reported an invalid forward
sample instead of the previous 50 cm. This supports a controlled settling
comparison; it does not by itself prove a timing fault or an exact head angle.

The follow-up image is **`build_make/robocar_width_servo_settle.uf2`**. It keeps
the same wide pulse mapping and adds:

* A minimum **1000 ms wait after every stopped diagnostic scan position**,
  including the first 90-to-30 move. Mission scans retain their existing waits.
* Held-angle raw echoes after settling. They appear as sonar `raw_echo` debug
  events with the requested angle and through read-only `ROBOECHO` timing.
  Forward distance/range validity, profile validity and clearance remain
  invalid while held, even when the held angle is 90. STOP/lease/revocation
  cancel pending pings before a fresh forward median can be acquired.
* A linked `servo_stopped_settle_ms` descriptor and `ROBOSERVO settle_ms=1000`
  report. The verifier checks its actual initialized ELF bytes.
* A 40-second desktop request limit, allowing roughly 20–30 second stopped
  sweeps without a false 20-second timeout. Reopen the updated dashboard to
  load that limit. No automatic retry or movement is added.

Build and verify this follow-up with:

```sh
SERVO_WIDE_TRIAL=1 bash tools/build_width_estimation.sh robocar_width_servo_settle
telemetry_gui/.venv/bin/python tools/verify_firmware.py \
  --elf build_make/robocar_width_servo_settle.elf \
  --uf2 build_make/robocar_width_servo_settle.uf2 \
  --servo-wide-trial --stopped-settle-ms 1000 \
  --output validation/width-servo-settle-firmware-manifest.json
```

The real perception-task host test has a separate 1000 ms variant that asserts
trigger admission occurs after the delay at every detailed scan position,
while keeping mission results unchanged. It also tests settled held echoes
without publishing forward validity. Physical confirmation remains pending.

## First wide trial

Use `build_make/robocar_width_servo_trial.uf2` only as the next physical
calibration trial. The overhead photos at commands 30 and 150 suggest roughly
30–40 degrees of physical deflection either side of forward, rather than the
60 degrees assumed by those command labels. These are perspective-dependent
photo estimates, not verified angle measurements. The earlier verbally
reported 30/90/150 bearings must not be treated as an independent calibration.

The controlled scene comparison supports checking angular travel first:

* Box, reported 15 cm wide at approximately 50 cm: all thirteen slots returned
  49–52 cm; five fine values were 50,49,50,50,50 cm. Both edges were unresolved.
* Box removed with robot/surroundings unchanged: all thirteen full slots and
  five fine slots reported repeated clean no returns (masks 8191 and 31).
* PWM readback was OK in both sweeps, which establishes register settings
  only. It does not establish shaft bearing, electrical PWM, or settling.

## What the separate trial changes

The existing driver maps 0..180 software degrees onto 1000..2000 us. With
the existing -10 software-degree alignment offset, a 30/90/150 scan writes
1111/1444/1777 us. The trial doubles pulse displacement about the existing
1444 us forward position. It does not use the 500/2500 us extremes.

| Requested direction | Normal image pulse | Wide trial pulse |
| --- | ---: | ---: |
| 30 degrees | 1111 us | 778 us |
| 60 degrees | 1277 us | 1111 us |
| 90 degrees, forward | 1444 us | 1444 us |
| 120 degrees | 1611 us | 1777 us |
| 150 degrees | 1777 us | 2110 us |

Trial writes have hard limits of **750..2150 us**, including direct pulse
calls and out-of-range angle inputs. GP12/PWM6, 50 Hz timing, stopped-only
USB holds, 45-second hold expiry and local STOP cancellation remain in use.
There is no startup scan or motor command. GP20 still belongs to the existing
local autonomous mission: leave it untouched during this diagnostic.

The trial is a hypothesis test of servo travel based on the photos. It does
not establish the servo's model/rated electrical range, exact physical
bearings, beam width, or physical object-width accuracy. The normal build is
unchanged unless `SERVO_WIDE_TRIAL=1` is explicitly selected. Canonical UF2s
and the previously working calibration UF2 are not overwritten.

## Historical physical check for the withdrawn wide trial

Do not repeat this wide-trial procedure. It is retained as experiment history;
current testing uses the restricted pulse limits described above.

1. Flash the separate trial with the wheels raised. Keep the robot level for
   startup, DISARMED and Auto scan OFF. Reconnect to the existing broker.
2. Use the existing Calibrate → Ultrasonic / servo holds to check 30, 90 and
   150. The PWM readback must match the trial column. Forward should have
   the same pose as the preceding image.
3. Check the actual direction perpendicular to the two transducer faces
   against a protractor above the pivot. Here 0 is right, 90 is forward and
   180 is left. The labels remain requests, not position feedback.
4. If the head reaches a mechanical stop or buzzes against the bracket,
   cancel the hold with local STOP and use the previous calibration image.
   Do not force the head by hand.
5. Once the wider physical travel is verified, repeat the same stopped box
   scan with open space beside the box. A useful result must bracket both
   edges. If either edge remains outside the sweep, width stays unresolved.

Changing the pulse mapping invalidates all previous servo/beam fits in the
desktop geometry profile. Keep geometry unapplied until the new physical
angles are measured. The change never upgrades `width_valid` or treats
no-return slots as navigation clearance. See
[width geometry calibration](WIDTH_GEOMETRY_CALIBRATION.md) for the later
beam fit and independent width validation.

## Build and verify the actual linked profile

```sh
SERVO_WIDE_TRIAL=1 bash tools/build_width_estimation.sh robocar_width_servo_trial
telemetry_gui/.venv/bin/python tools/verify_firmware.py \
  --elf build_make/robocar_width_servo_trial.elf \
  --uf2 build_make/robocar_width_servo_trial.uf2 --servo-wide-trial \
  --output validation/width-servo-trial-firmware-manifest.json
```

The build-profile stamp includes the trial flag so switching between normal
and trial builds rebuilds the objects. The firmware exports a 14-byte pulse
profile descriptor used by the driver and the read-only USB `ROBOSERVO`
report. Verification reads that descriptor from the ELF, checks the reviewed
limits/profile and verifies all UF2 bytes against the ELF. Omitting the
`--servo-wide-trial` label when verifying the trial is rejected.

Host tests use the real servo driver with MMIO capture for both profiles:
golden scan pulses, unchanged forward pulse, monotonicity, hard clamps and
GPIO/PWM fault detection. Other tests cover stopped hold ownership, lease
expiry and STOP. They do not measure physical travel or guarantee mechanics.
