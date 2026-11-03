# Automatic scans, calibration and manual command feedback

Updated 28 October 2026. This guide supersedes the earlier 105-byte full-frame
and one-shot-only scan instructions. Existing connection profiles and local
credentials remain intact. No robot was flashed or actuated during development.

## Start the updated system

1. For dashboard movement tests, manually flash **firmware/robocar_mqtt_bench.uf2**.
   For the autonomous assessment use **firmware/robocar_full_system.uf2**;
   that image rejects MQTT driving commands.
2. Keep the chassis level and still for startup IMU calibration. Sonar starts
   enabled for the operator-confirmed wiring; motors start disarmed.
3. Start the laptop broker using **telemetry_gui/run_broker.cmd**, entering the
   laptop's current Wi-Fi IPv4 address. Leave the broker window open.
4. Close the previous GUI and open **telemetry_gui/run_dashboard.cmd**. Use
   **Connection / USB** to load the profile, configure the broker IP and connect.
   If the IP/network changed, apply the new robot settings over its normal COM
   port and use **Save on robot** for durable network configuration.

See `SETUP.md` for dependency installation and the complete USB/network steps.

For the current stable-value presentation, 23 cm/manual-lock explanation,
prioritized telemetry retries, stopped-scan feedback and expanded per-sensor
calibration menu, see [the latest GUI fixes](GUI_REFRESH_20261028.md).

## Automatic stopped scans

Open **Ultrasonic**, select **Enable Auto scan**, choose an interval and click
**Apply settings**. Default requested interval is **2.0 seconds**. The setting
is acknowledged only by a new matching snapshot from the same boot; timeout is
shown if the request is not acknowledged. Receiving data, opening the GUI or
reconnecting does not automatically send configuration or start a scan.

The interval is a **minimum start-to-start interval**, not a promise that a full
profile completes every two seconds. There is one scan owner and no overlapping
sweeps. The acquisition uses five coarse medians, eight remaining profile
medians and five targeted fine medians: 18 acquisitions, with three valid echoes
per median, bounded retries, acoustic spacing and requested servo settling.

The UI shows requested interval, elapsed acquisition time, progress out of 18,
last completed duration, profile age and pause reason. Firmware timing uses the
robot clock from scan start through profile publication. It does not measure
physical shaft position or prove that settling completed mechanically.

The real acquisition task's **host model** takes 4,308 ms for the successful
fixture, 4,432 ms with a missing ray and 6,540 ms with no echoes. These are
synthetic clock/immediate-echo results, not physical measurements. Actual timing
appears in the GUI after flashing. See `validation/scan-timing-model.json`.

Sweeps pause during manual permission/arming/driving, autonomous navigation,
motion or IMU recalibration. Between sweeps the sensor is commanded forward;
there is at least a 600 ms hold for recentering and forward acquisition. Missing
echoes remain invalid; they never become permission to drive. Persistent invalid
forward echoes can time out the recenter stage after one second so disarmed
diagnostic scans remain possible. Rotation invalidates forward-range feedback,
and control tasks continue enforcing fresh forward clearance before movement.

**Settings are RAM-only on the robot.** Auto scan resets OFF after reboot and
the interval resets to 2.0 s. Applying settings changes the current session;
network profile saving does not save scan/calibration settings. Disabling Auto
scan prevents subsequent sweeps and lets the owned sweep finish. Local GP21 can
abort a sweep; turn Auto scan OFF to prevent later scheduled sweeps. STOP / DISARM
stops/disarms driving and is not the periodic-scan configuration switch.

## Manual MQTT controls

Turn Auto scan OFF and wait for the sweep to finish, the sensor to recenter and
fresh forward readings. Leave more than 25 cm forward clearance, including for
reverse/turn tests. Initially lift the wheels.

1. Use the bench image and 200 ms telemetry. Wait for valid/calibrated IMU and
   encoders, stopped motors and current control/sensor data.
2. Press/release local **GP20**, then click **START / ENABLE** within 15 seconds.
3. Wait for returned **MANUAL ARMED** state. A queued or accepted command alone
   is not evidence of motor movement.
4. Hold FORWARD, BACKWARD, LEFT or RIGHT. Release sends zero-target HOLD.
5. **STOP / DISARM**, local GP21, expired sender lease, stale data, loss of
   permission or connection loss stops/disarms. Reconnection never resumes motion.

The current GUI uses a cross-shaped directional pad with STOP in the center;
START / ENABLE is the explicit PC opt-in. The ready/armed badge and adjacent
reason replace the old checkbox and six-wide button strip. The robot must still
grant GP20 permission. If full telemetry arrives without a heartbeat, the GUI
names the configured heartbeat topic and subscription failure rather than
bypassing liveness. Hover the top broker/status bar for per-topic receive counts.
See [the current control/readout fixes](GUI_REFRESH_20261028.md) for the latest
network corrections, IMU display behavior and sonar point/boundary annotations.

The full telemetry now carries a durable result, validity bit and command
sequence, so a lost debug record does not hide the last result. Rejections name
malformed data, wrong boot, stale command, no permission, replay, safety hold,
unhealthy sensors, permission expiry, missing ARM, moving robot or assessment
firmware. New GP20 permission clears an old result so an earlier sequence-zero
acknowledgement cannot acknowledge a new request. Raw sender expiry/replay
checks remain unchanged. The sender lease remains 500 ms plus scheduling delay.

Fixed bugs include unsigned sensor-age underflow across core snapshots, and a
local-enable helper that could clear a motion-failure latch before checking it.
Readers permit only bounded cross-core publication skew (up to 20 ms), reject
larger future timestamps and retain normal stale-data limits. The snapshot clock
is also read after collecting data. Movement faults and known servo register
faults now remain blockers rather than being bypassed to enable buttons.

## Calibrate

Click the separate **Calibrate** button. It opens these workflows:

Use the button's arrow to choose IMU, Ultrasonic/servo, Wheel encoders or
IR/barcode directly. The dialog shows stopped/disarmed prerequisites, progress,
and a JSON report export. Passive captures wait up to three seconds for a fresh
sample without actuating the robot. An ultrasonic reference trial collects ten
distinct sensor acquisitions, skips invalid echoes and reports median/spread/error;
no offset is applied. WHITE/BLACK IR captures report contrast for each sensor.
Failed range/wheel candidates retain previous completed check results, and a
failed IMU calibration retains its previous valid bias.

| Subsystem | Supported workflow | Persistence |
|---|---|---|
| IMU | Stop/disarm, disable Auto scan, keep level and still, acknowledge the pose and request calibration. Collect 200 samples without blocking other tasks; show queued/acquiring/result, reason, progress and signed X/Y/Z biases. | RAM until reboot; startup recalibrates. |
| Ultrasonic / servo | Compare a fresh forward echo against an entered known distance and show the error. Inspect GP12 connection, power, physical rotation and reference distances. | No correction is silently applied or saved. |
| Wheel encoders | Capture count changes while manually rolling a measured distance; calculate counts per metre and show the proposed values. No powered motion is requested. | Guided result only; apply reviewed values to the documented hardware configuration and rebuild. |
| IR / barcode | Show live readings and guide black/white height, trimmer adjustment and barcode checks. | Physical adjustments, not a software calibration claim. |

The IMU builds a candidate independently of the accepted calibration. Invalid
pose, excessive sample spread, sensor read failure, timeout or movement cancels
or rejects it and retains the old biases. IMU measurements are invalid during
collection; three healthy normal acquisitions are required afterward. This
known-level accelerometer bias calibration is not a six-pose scale calibration,
magnetometer hard/soft-iron calibration or proof of hump-height accuracy.

## Servo and obstacle interpretation

The driver commands **GP12 / PWM slice 6A**, configured for 50 Hz at the existing
125 MHz clock. Readback reports mux, PWM configuration, compare value and output
disable faults. The requested 30–150° logical sweep retains the existing −10°
alignment correction. The reported pulse value is a register compare, not a
measured waveform, servo power voltage or shaft position.

Known PWM faults suppress profile/width validity and movement permission.
Correct registers still cannot detect a wrong physical port, reversed/loose
plug, inadequate supply, jammed linkage or failed servo. The user subsequently
reported that a loose connector caused the stationary servo and that movement
was restored. This does not calibrate physical angles. Check the three-wire GP12 connection and
power with the robot off before moving plugs; observe rotation during a manual
scan. A changing displayed angle does not establish physical movement.

The top-down plot uses measured ranges projected at commanded angles. It shows
return groups, sampled span, bracketed edge-angle intervals and an explicitly
assumed flat-face width estimate when supported. It never reconstructs a precise
box or converts missing echoes into clear background. Nearly equal slant ranges
trigger a movement/reflector warning. Physically stationary-sensor projections
are not valid object-width measurements. Calibrated physical width remains
unavailable until independent physical calibration/validation exists.

## Representation and verification

Full telemetry retains its original 840-bit v3 prefix and appends feature
revision 2: **1075 meaningful bits / 135 bytes / five checked zero padding bits**.
The 53 added bits carry the targeted flag, fine-window start and five 9-bit
medians; see [the two-stage guide](TWO_STAGE_SCAN.md). Archived revision-1
128-byte snapshots remain readable without fine data.
The 105-byte v3 and 102-byte v2 frames remain readable for archived data; they
cannot enable new feature commands. Heartbeat stays 84 bits / 11 bytes.

| Added data | Representation / checked range |
|---|---|
| Feature revision | 2-bit revision domain 0..3; current decoder accepts 1 or 2 at their exact archived/current frame lengths. |
| Auto scan enabled / interval / state | 1 / 7 / 3 bits; interval offset 0..118 means 1000+500n ms; eight states. |
| Last duration / current elapsed / progress | 16 / 16 / 5 bits; milliseconds saturate at 65535, zero unmeasured; 0..18 medians. |
| Per-sweep PWM fault latch | 1 bit; any observed PWM fault invalidates that entire sweep even if the registers recover. |
| Servo register status / compare | 3 / 12 bits; status 0..5, compare 0..2500 µs. |
| Calibration status / reason / progress / retained | 3 / 3 / 8 / 1 bits; six states, eight reasons, 0..200 samples, boolean. |
| Calibration sequence / each bias | 16 / 9 bits; wrapping sequence, âˆ’153..153 mg encoded with offset153. |
| Manual result valid / result / sequence | 1 / 4 / 16 bits; boolean, twelve results, wrapping sequence. |
| Wi-Fi / MQTT / Wi-Fi phase / IPv4 | 1 / 1 / 3 / 32 bits; boolean links, phase0..6, full network-order IPv4. |

`CALIBRATE_IMU` is a four-bit command in one byte. `SET_AUTO_SCAN` is twelve
meaningful bits in two bytes (kind2 + subcode2 + enabled1 + interval offset7).
Both validate zero padding and ranges. All packed shared state uses the existing
mutex; ISR data remains separated. Cortex-M0+ ABI evidence, wire tables, bounds,
RAM comparisons and current hashes are regenerated in `validation/`.

Host evidence includes actual C decoding/encoding, all 65,536 two-byte commands,
1,000 randomized full-frame round trips, IMU numerical/driver/recovery tests,
candidate-calibration failures, concurrent state, actual motion/PID through mocked
motor calls, real scan scheduling/acquisition through mocked sensors, and
isolated loopback broker/GUI tests. No test establishes real PID tuning, physical
servo rotation, width accuracy, Wi-Fi range or complete course operation.
