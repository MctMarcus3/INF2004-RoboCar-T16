# Add ultrasonic protection to the line-follow test

The driver and acquisition task already run in the line-test image. That image
deliberately omits ultrasonic motor protection. The existing
**`firmware/robocar_full_system.uf2`** includes line following, forward-range
stopping, stopped obstacle scans and the avoidance coordinator. No additional
driver or wiring change is required merely to select this software integration.
Actual reliable ranging, scan geometry and avoidance still need hardware checks.

The user has reported basic line following and, with a broad flat box 40–60 cm
ahead, a roughly correct ultrasonic distance. This demonstrates response under
that target condition; it does not establish reliable echoes in open space or
while moving, nor accurate obstacle width.

## First combined check: wheels raised

1. With the current robot stopped, set **Auto scan OFF**. Put a broad flat box
   40–60 cm directly ahead. Wait for a steady **Forward distance** and
   **Range readout status: RECEIVING**. An amber held value is not current
   clearance. Three successful forward samples are needed to warm up the median.
2. Switch motor/battery power off. Hold the green Pico W's **BOOTSEL** while
   connecting its USB data cable, then release it. Copy
   **`firmware/robocar_full_system.uf2`** onto **RPI-RP2**. Let it reboot normally.
3. Raise the wheels, keep the robot level and stationary, and place black tape
   under its IR sensors. Turn normal robot power on. Reopen this repository's
   **`run_dashboard.cmd`** and connect to the broker. Saved connection settings
   remain in the reserved flash profile sectors.
4. Confirm the banner no longer says LINE TEST. Wait for a calibrated valid IMU,
   valid encoders, fresh line/range readings and **Autonomous start ready**. Keep
   the box 40–60 cm ahead and Auto scan OFF.
5. Press/release physical **GP20**. Wheel targets should become nonzero. Move the
   box to approximately **23–24 cm** in front and check that wheel targets and
   outputs drop to zero. Let the mission's five-point coarse scan finish:
   **30°, 60°, 90°, 120°, 150°**, then return to **90°**. The robot disarms and
   stays stopped. Press **GP21** if you need to cancel the scan.
6. Confirm **Motors stopped: YES**, zero wheel targets and a disarmed state.
   Verify local GP21 stopping before a floor test. Do not infer successful
   obstacle bypass from a stopped-wheel test or a plotted acoustic span.

## Differences from the five-second diagnostic

- **The full-system image has no five-second run limit.** GP20 starts the
  autonomous coordinator; **physical GP21 stops it**. MQTT movement buttons are
  disabled in the assessment image.
- Normal straight-line target is **15 cm/s**, with the existing autonomous
  **55% PWM cap**. Those values are software settings, not verified physical
  speeds. The isolated line image used a 4 cm/s target / 25% cap. Start with the
  raised-wheel check above.
- Full-system starts require valid forward range above **25 cm**. It stops or
  holds motion on invalid/stale range. A missing echo is never treated as an
  infinitely clear path. The emergency local safety check also disarms at
  **15 cm or less**. Near-range filtering and physical stop latency need testing.
- A mission requests its own obstacle scan. The GUI's optional Auto scan setting
  is for stopped diagnostic sweeps and pauses during autonomous navigation; it
  does not need enabling for obstacle handling.
- Full-system can search for a lost line and execute barcode actions. The current
  obstacle workflow stops after its coarse and targeted fine scans for inspection; it does not
  automatically attempt a detour. These other behaviours were omitted from the
  five-second image and are not established by the short line-follow observation.

See [the current coarse-scan workflow](TWO_STAGE_SCAN.md) for progress,
per-angle returns, cancellation and restarting after inspection.

If the distance disappears when the box is removed, first provide a suitable
reflecting surface in range; the current sensor cannot prove a clear path from
silence. If it fails with the same flat box still correctly positioned, capture
logs before starting and through the failure. Check mounting and electrical
connections with power off rather than bypassing the full-system range guard.

Firmware/source hashes and profile mode are verified by `tools/check_release.py`.
This guide does not claim physical accuracy, complete-course operation or
calibrated width. No software tool flashes or drives the robot for this check.
