# Local line-follow test — no obstacle protection

Flash **`firmware/robocar_line_follow_test.uf2`** only for this isolated test.
The full-system assessment and MQTT manual images retain their sonar guards.
The line-test image does not require a valid ultrasonic reading, a working servo,
Wi-Fi or MQTT to run. Sonar acquisition/logging continues, so `FAULT_NO_ECHO`
can remain visible. This mode never treats a failed echo as valid clear space.

The test boots disarmed and requires a fresh local **GP20** press after releasing
the button. It commands a 4 cm/s straight target (steering wheel targets capped
at 5 cm/s), caps each motor at 25% PWM, and ends after a nominal five seconds.
Motor output is cleared on the first motion-task release at/after the deadline;
this is a software bound, not a measured physical stopping time or speed.
**GP21 stops/disarms.** Line loss, unknown/stale line readings, bad encoder
feedback, stall, stale control data, IMU failure/impact or calibration also stop
the test. There is no recovery search, barcode manoeuvre or obstacle avoidance.

Once a run starts, any stop consumes that run. GP20 cannot restart it until the
Pico restarts. A failed start does not consume a run. Pressing GP21 while already
idle does not consume a run. No movement command is accepted over MQTT, and the
GUI makes clear that its STOP button is not a remote stop for this image.

## Flash and run

1. Switch robot motor/battery power off and raise the wheels for the first check.
   Hold the Pico W's **BOOTSEL**, connect its USB data cable, then release BOOTSEL.
2. When **RPI-RP2** appears, copy **`robocar_line_follow_test.uf2`** from this
   repository's `firmware` folder onto it. The drive disappearing means the Pico
   has rebooted; do not wait for that drive to return.
3. Close the old dashboard and open this checkout's **`run_dashboard.cmd`**.
   Start the laptop broker and connect with the existing saved network settings.
   Reflashing these images does not overwrite the reserved saved-profile sectors.
4. Check the banner says **LINE TEST · 5 s MAX · NO OBSTACLE PROTECTION** and the
   navigation state says **LINE TEST READY**. Turn Auto scan OFF for a quiet test.
   Wait for a valid, calibrated IMU and valid encoder feedback. Position black
   tape under the IR sensors; **Local start readiness** must say **Line test ready**.
   Both sensors reading WHITE/LOST prevents starting; adjust position or the IR
   module's physical threshold until black and white are distinguishable.
5. For the initial raised-wheel test, keep the robot level with the sensors over
   black tape. Press/release **GP20**. Check forward wheel direction. Press **GP21**
   to stop early, or observe the automatic cutoff. The GUI reports **LINE TEST ENDED**.
6. Restart the Pico for a floor test, place it on a short unobstructed straight
   black track, and wait for readiness again. Press/release GP20 and keep GP21
   accessible. Expect a short run, not a complete course. Stop for wrong direction
   or poor tracking; physical encoder polarity, IR thresholds and PID still need
   verification. Keep people, pets and objects out of this short test area.

Do not use the MQTT arrow buttons with this image. Powering on, connecting the
GUI or reconnecting a broker does not start a run. Saved Wi-Fi settings survive;
the one-run latch and timer are RAM-only and reset when the Pico restarts.

## Build and representation

From the repository root:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\build_full_system.ps1 -LineFollowTest -Publish
```

Configuration: `SMP=1`, `BUDDY1=1`, `CONSOLE=usb_cdc`, `WIFI=cyw43`, DHCP/DNS
enabled, `MQTT_MANUAL_TEST=0`, **`LINE_FOLLOW_TEST=1`**. The new mode is explicitly
part of the build-profile cache key and cannot be combined with MQTT bench mode
or the older automatic offline test.

Navigation values **12=READY, 13=RUN, 14=DONE** use the existing four-bit field;
values 0–11 retain their meanings. Telemetry remains **1022 meaningful bits in
128 bytes**, with two checked padding bits, and heartbeat is unchanged. Use the
updated GUI/codec: older decoders correctly reject these previously unused state
values. The existing two-bit `offline_phase` and three-bit stop-reason fields
hold the mutually exclusive test's state. A single atomic 32-bit wrapping
millisecond start clock adds four bytes in this profile, protected by atomic
loads/stores; all compound phase/ownership changes use the RobotState mutex.
No new struct or text command is sent over MQTT.

The dedicated native regression uses the real local-start, debounced-button,
navigation, motion/PID and encoding functions with synthetic clock/GPIO/feedback
and an actuator sink. It checks held-at-boot GP20, GP21, refusal to restart,
line/encoder/IMU/freshness gates, deadline and timer wrap, steering and output
caps. Three actual C-encoded state frames are decoded in Python. These are
software tests; wheel movement, speed, electrical safety, physical stopping
latency and floor tracking are not verified by them.

The verified image's checksum, static RAM and linked mode are recorded in
`validation/line-test-firmware-manifest.json`. This build prepares files only;
no tool flashes or drives the physical robot.
