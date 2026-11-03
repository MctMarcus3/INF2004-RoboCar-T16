# Obstacle stop, coarse scan, targeted fine scan, remain stopped

**Stage 3 is now integrated after fine acquisition.** See
[obstacle location and conditional width profiling](STAGE3_OBSTACLE_PROFILING.md).

Flash **`firmware/robocar_full_system.uf2`** for line following with this new
sequence. Reopen **`telemetry_gui/run_dashboard.cmd`** from the same checkout.
The GUI must match: telemetry now carries the fine window in revision 2.
`robocar_mqtt_bench.uf2` is for manual MQTT testing; the separate five-second
line-only image does not provide this autonomous obstacle workflow.

## Sequence

1. With Auto scan OFF and a clear line ahead, press physical **GP20** to start.
2. A fresh forward median at or below **25 cm** requests a stop. The coordinator
   waits for its STOP acknowledgement and stationary wheel feedback before scanning.
3. **Stage 1:** command **30°, 60°, 90°, 120°, 150°**. At each angle collect three
   valid echoes and store their median. Select the nearest valid coarse return;
   equal distances favour the angle nearest forward (90°).
4. **Stage 2:** return the servo to that region and acquire five medians at
   **5° spacing**. For example a nearest coarse angle of **90°** gives
   **80°, 85°, 90°, 95°, 100°**. A nearest angle of 60° gives 50°–70°.
   The window shifts inside the safe commanded range at the ends: coarse 30°
   gives **30°, 35°, 40°, 45°, 50°**; coarse 150° gives **130°–150°**.
   All five positions are distinct. Every fine median also uses three valid
   echoes, with no samples carried across angles or stages.
5. Publish the fine nearest return as the improved angular location when any
   fine medians exist. If none exist, retain the coarse location and explicitly
   report missing fine returns. No echo is treated as clear space.
6. Run Stage 3 on the acquired medians: publish nearest-surface location and an
   acoustic width estimate only when both edge transitions support it.
7. Command the sensor back to **90°**, resume forward monitoring, disarm and
   **stay stopped**. Auto scan switches OFF. No driving, detour or restart follows.

At each position, at most five attempts are allowed to obtain three valid echoes.
Fewer than three leaves that position unknown. Normal successful scans use
**30 valid echoes across ten positions**. Progress counts medians, not raw pings.
Servo settling and minimum ping spacing are retained; scan duration is measured
by firmware, not assumed to be two seconds. **GP21 cancels either stage** and
prevents the next scan angle from being commanded. A new explicit GP20 start is
required after an obstacle has been removed and readiness passes.

If coarse acquisition yields no usable return, or a known PWM fault prevents a
trustworthy target region, fine scanning is skipped and the robot remains stopped.
Partial echoes produce a partial result even if the remaining fine medians succeed.
The separate **Scan while stopped** button retains its detailed 13-slot sweep plus
five fine medians; it is not the ten-position autonomous sequence.

## Dashboard and logs

Open **Ultrasonic**. Stage, requested angle, progress **0–10**, actual duration
and profile age remain visible. The information panel lists all five coarse
medians, the fine window, **F1–F5 angle/distance medians**, and fine localisation.
Purple squares F1–F5 show independently acquired fine returns on the top-down
plot; no intermediate obstacle outline is invented. Scroll the information
panel for the lower fields. Gray points and historical labels mean old data.

For all three inputs to a median: **Debug logs → sonar → Minimum severity DEBUG**.
`raw_echo` carries `angle_deg`, `phase`, `raw_cm` and `attempt`; `filtered_ray`
carries `filtered_cm`, `valid_samples` and `attempts`. Phase 1 is coarse and
phase 2 is fine. The bounded, nonblocking log queue can drop records under load;
telemetry carries the resulting medians independently of diagnostic delivery.

The coarse array and local fine window are sparse acoustic observations. They
do **not** establish full object boundaries, calibrated physical width or a safe
bypass path. A 5° command step is angular sampling, not verified shaft precision
or ultrasonic beam resolution. Confirm physical movement, mounting and readings
against a stationary target; the previously loose servo plug has been reported fixed.

## Manual first test

1. Copy the full-system UF2 to RPI-RP2 using the usual BOOTSEL procedure; wait for
   the drive to disappear. Reopen this checkout's dashboard and connect to your
   existing broker. Saved robot network settings are not changed by this feature.
2. Start with wheels raised, chassis level, IR sensors positioned over the line,
   Auto scan OFF and a broad target about 40–60 cm ahead. Check live valid data.
3. Press GP20, then bring the target to roughly 23–24 cm. Verify the wheels stop
   **before** the first coarse angle. Keep hands clear of rotating parts.
4. Observe the five coarse positions, return to the selected region, five smaller
   steps and the final return to forward. Compare F1–F5 and fine location with
   the target. Verify zero wheel targets and disarmed/stopped state afterwards.
5. Test GP21 cancellation during fine acquisition. It must stay stopped without
   continuing the fine sweep or starting another scan. Clear the target before
   any later GP20 start.

Software tests use simulated echoes/clock/PWM and offscreen GUI data. They cover
outliers, retries, absent returns, both end windows, distinct fine angles,
refined versus coarse-only locations, PWM faults, cancellation, stopped hold,
packed C-to-Python frames and old-frame compatibility. Physical fine angles,
settling, range accuracy and localisation accuracy still require robot testing.
