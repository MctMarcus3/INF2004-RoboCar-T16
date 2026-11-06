# Width estimation without a background wall

The newer `robocar_width_calibration.uf2` adds stopped servo holds and a measured
desktop geometry/beam workflow. See [width geometry calibration](WIDTH_GEOMETRY_CALIBRATION.md).
It retains the open-space acquisition described below; it does not invent
edges or automatically claim physical-width accuracy.

The current experimental image is `build_make/robocar_width_estimation_open_space.uf2`.
It replaces the first attempt, `robocar_width_estimation.uf2`: the user's
empty-scene test produced zero no-return markers with its narrow timeout window.
It is built from this checkout and uses the normal autonomous profile. GP20
still starts autonomy; use **Scan while stopped** for stationary width tests.
This does not reproduce unspecified changes in the separately supplied
`robocar_scan_diagnostic.uf2`, whose source was not supplied.

## What changed

An angle retains one of three outcomes: a median of three valid echoes,
repeated no return, or unknown/fault. No return requires all five attempts at
that angle to have no detected rising edge, or to complete an ECHO pulse beyond
the supported 400 cm range. One malformed short pulse, stuck-high ECHO, denied trigger,
cancelled acquisition, or mixture of hits and insufficient valid echoes leaves
the angle unknown. The initial rising-edge deadline remains 30 ms. A missing
falling edge times out as a fault after 90 ms; a pulse still high at that limit
is never no-return evidence. The 60 ms minimum trigger spacing and one-active-ping
rule remain, so a longer pending transaction delays the next trigger.

The bounded wait accepts the completed 38 ms no-obstacle pulse documented
in [Elecrow's HC-SR04 datasheet](https://www.elecrow.com/download/HC_SR04%20Datasheet.pdf).
It also accepts completed longer out-of-range pulses; individual modules need
not match a particular 38 ms band. This does not assume which timing the user's
module actually produces. `ROBOECHO` reports its last result, pulse duration,
transaction duration and age over USB without changing settings or actuators.

A tentative edge requires two consecutive sampled angles beyond that side of
the foreground to carry repeated-no-return evidence. There must also be at
least two actual foreground hits; targeted scans require two valid fine hits
in the selected group. Both sides must have measured background or tentative
edge evidence. Invalid holes, all-missing scans and scan limits do not create
a width. New fine observations replace coarse evidence at duplicate angles.

The width uses the existing flat-face edge-midpoint projection. The dashboard
shows **low confidence · no-return edges**, tentative edge brackets, actual
sampled span and the angular sampling bracket. No-return slots are not plotted
as invented points. Older revision-2 firmware remains readable but its generic
missing echoes cannot supply this evidence. Packet size is unchanged.

A bounded nearly constant-range cluster retains a low-confidence acoustic
detection estimate when both exterior transitions meet the same evidence
rules. Similar slant ranges alone cannot erase those boundaries. A uniform
scan without boundaries remains unresolved, and no physical-width or
navigation validity is granted. The equal-range warning remains visible.

A disconnected ECHO wire or angle-dependent echo loss can mimic no return.
Repetition reduces isolated misses but cannot prove an object's physical edge.
These estimates remain uncalibrated and do not grant navigation clearance,
profile validity or calibrated physical-width validity. Confirm against a ruler
and repeat scans; production accuracy has not been established.

## Build on this Apple Silicon Mac

From the repository root:

```sh
bash tools/prepare_width_build.sh
bash tools/build_width_estimation.sh robocar_width_estimation_open_space
python3 tools/verify_firmware.py --elf build_make/robocar_width_estimation_open_space.elf \
  --uf2 build_make/robocar_width_estimation_open_space.uf2 \
  --output validation/width-estimation-open-space-firmware-manifest.json
```

The first helper downloads Arm GNU 15.2.Rel1 and Pico SDK 2.3.1 into ignored local
folders. It does not install system packages. The build creates a separate
image and does not refresh canonical firmware, overwrite the supplied UF2,
flash a board, or send movement commands. Existing reserved network-profile
flash sectors remain outside the application image.

## Physical test

1. Keep the wheels raised and the robot stopped while flashing the new UF2
   through BOOTSEL/RPI-RP2. Keep it level during startup IMU calibration.
2. Close and reopen the dashboard from this checkout, connect to the existing
   broker, and verify **PICO W · LIVE DATA** and heartbeat ONLINE. The updated
   GUI must be running before revision-3 telemetry can be decoded.
3. With the robot DISARMED and Auto scan OFF, place a measured flat box centrally
   about 40–50 cm from the ultrasonic head. Leave open space beyond its sides.
   Ensure the sensor's beam reaches the middle of its face.
4. Click **Scan while stopped**, leave the target and robot still, and wait for
   completion. All timeout attempts can make this slower than a scan of solid
   reflectors. Inspect the result within 15 seconds of completion.
5. Look for **No in-range echo · 5 attempts** in outer angle slots and a
   **low confidence** width estimate. A mixed or malformed slot stays invalid.
   If the object reaches the scan limits, move it farther away or centre it.
6. Record actual width, estimated width, angular bracket and reason text for
   three scans at each of several distances. A partial acquisition can still
   have a tentative width: missing range data never becomes a valid free-space
   map. Use Debug logs → sonar → DEBUG → Export logs for rejected cases.

Before measuring width, run an empty-scene control. No object means width stays
unresolved; the control checks that outer slots explicitly report no in-range
echo instead of every missing sample being generic invalid. To read actual
module timing from the latest ping:

```sh
telemetry_gui/.venv/bin/python tools/read_echo_status.py
```

Status names distinguish measured distance, no rise, completed out-of-range
pulse, no falling edge, malformed short pulse and canceled transaction. A large
age means no recent completed transaction; it is not a current sensor diagnosis.

Software verification uses real C acquisition with simulated echoes/clock/PWM,
C-to-Python frames, rejected fault cases and offscreen Qt rendering. It does
not establish physical width accuracy, servo alignment or motor-stop latency.
