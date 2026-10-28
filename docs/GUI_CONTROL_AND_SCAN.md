# Manual controls and ultrasonic profile testing

Current automatic-scan, calibration, command-feedback and 128-byte protocol instructions: [Auto scan and calibration guide](AUTO_SCAN_AND_CALIBRATION.md).

Updated 28 October 2026. The screenshot shows working Wi-Fi/MQTT, heartbeat and
fresh forward sonar. It does not establish manual permission, servo movement,
object width accuracy or autonomous navigation.

## Why controls were grey

The GUI checkbox is only PC opt-in. START also requires the **manual bench
firmware**, fresh Pico telemetry/heartbeat and local permission from **GP20**.
Directions require the robot's subsequent **MANUAL ARMED** acknowledgement.
The old GUI combined all failures into one vague message. The updated firmware
reports build capability and fourteen separate readiness blockers; the new GUI
spells them out. The assessment image deliberately has no MQTT driving handler.

A navigation snapshot could also overwrite a new local start/permission grant.
Publication now checks a mutex-protected ownership generation and cannot replace
a newer start, stop, manual permission or stopped scan with stale state.

## Load the update and test

1. Keep the wheels raised for initial motor checks. Flash
   **firmware/robocar_mqtt_bench.uf2** using BOOTSEL and RPI-RP2. Copy it once;
   the drive disappearing means normal reboot. Do not wait for that drive to
   return. No robot has been flashed automatically.
2. Close the existing dashboard and double-click **telemetry_gui/run_dashboard.cmd**.
   Keep Mosquitto running. Reconnect to your LAN broker using the saved profile.
   Existing durable robot network settings are preserved by ordinary UF2 flashing.
3. Sonar acquisition now enables at boot for the wiring you have confirmed.
   There is no repeated USB hardware confirmation. Motors remain disarmed;
   enabling acquisition does not make a measurement valid or prove servo motion.
4. Wait for a live heartbeat, fresh data, calibrated IMU and valid encoders.
   Maintain more than 25 cm forward clearance, also for reverse/turn tests.
   Use 200 ms telemetry. The manual tab now states any remaining blocker.
5. Press and release the physical **GP20** button. Click **START / ENABLE**
   in the always-visible manual panel within 15 seconds; START also opts in on the PC.
   Wait for **MANUAL ARMED**, then hold a direction button. Release requests zero
   speed. **STOP / disarm** or local **GP21** ends the permission. Repeat GP20
   before another manual session. Changing windows also ends the session.

## Run a profile without driving

1. End the manual session and wait for **Motors stopped: YES**. Do not press GP20.
2. Click **Scan while stopped** beside the diagnostic controls. This also works
   in the updated assessment image. It is disabled during manual/autonomous
   operation, motion or another diagnostic scan.
3. Keep the robot still for about 8–15 seconds. Observe that the ultrasonic
   sensor itself rotates through the requested directions. A changing GUI angle
   only proves a software request, not physical rotation. The sensor must be
   mounted on a working, powered servo connected to GP12.
4. Watch **Scan result** and **Valid profile rays**. A complete acquisition
   displays its nonzero returns. Partial acquisitions show usable returns too;
   invalid/missing echoes remain omitted. The servo returns to 90 degrees and
   fresh forward ranging resumes. Local GP21 cancels an active diagnostic scan.
5. Use a stationary object with visible background on both sides, within the
   30–150 degree scan. **Apparent width** is a bounded acoustic chord estimate,
   not calibrated physical width. If either edge is unresolved or only a single
   angular sample finds the object, width remains unavailable. A broad wall or
   a fixed sensor can give 13 valid ranges without a usable object width.
   Profiles expire after 15 seconds; click Scan again to refresh.

The application still requires all conservative validity checks before using a
profile for autonomous avoidance. Showing partial data never relaxes those checks.

## Software evidence and physical limits

Both new RP2040 UF2 files were built and verified against their ELF flash bytes.
The host tests exercise the real acquisition task with simulated sensor I/O,
complete/partial/no-echo/unresolved-boundary/canceled scans, readiness masks and
navigation publication across ownership changes. GUI and isolated real-broker
checks cover binary commands, arming acknowledgements, releases/stale stops,
stopped scans, partial plots and width availability. The base v3 prefix uses105 bytes; current feature telemetry uses128 bytes;
the desktop retains v2 read compatibility. See the validation manifests and
test reports for executed results.

Actual motor direction/speed/braking, PID tuning, physical servo rotation, ECHO
voltage, sensor calibration, width accuracy and full autonomous operation still
require hardware tests. No real robot driving was performed by these tests.


For the28 October top-down obstacle view, sensor log filters/exports, IMU fixes
and always-visible manual MQTT panel, see [the updated sensor/debug guide](SENSOR_DEBUG_AND_VISUALIZATION.md).
