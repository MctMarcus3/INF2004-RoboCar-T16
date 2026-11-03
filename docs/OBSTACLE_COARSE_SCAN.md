# Obstacle stop → five-point coarse scan → remain stopped

Use **`firmware/robocar_full_system.uf2`** and the matching dashboard from this
checkout. This is the user's selected stop-and-inspect workflow, not automatic
obstacle bypass.

1. Press local **GP20** when autonomous readiness passes. Normal forward range
   monitoring and line following continue.
2. A fresh valid forward range **at or below 25 cm** requests a motor stop.
3. The coordinator waits for the STOP request to be acknowledged, no active
   motion request, and **Motors stopped: YES**. The motor task requires its
   stationary dwell before reporting this. It does not turn the sensor while
   the wheels are still stopping.
4. One mission sweep samples commanded positions **30°, 60°, 90°, 120°, 150°**
   in that order. Each position uses three valid echo samples and their median,
   with up to five attempts; a missing return stays unknown. Servo settle delays
   and the driver's minimum ping interval are retained.
5. The sensor is commanded back to **90°** and normal forward acquisition resumes.
   The robot **disarms and stays stopped**. There is no fine sweep, line search,
   automatic detour or automatic restart after this coarse result.

Only an autonomous **obstacle stop** starts this sweep. GP21, disarmed boot,
invalid/stale range and other safety stops do not start one. **GP21 cancels an
active scan**, recenters the sensor, and disables automatic diagnostic scanning.
The next-angle actuator write checks current scan ownership again under the
state mutex, so a canceled acquisition cannot command the next scan position.

The one-shot mission completion switches the optional Auto scan setting OFF,
preventing another automatic diagnostic sweep after the result. This is a
RAM-only setting; the operator can explicitly enable it later if desired.
The GUI's **Scan while stopped** remains a separate detailed diagnostic
(13 angle slots plus five targeted fine positions), accepted only while stopped.

## Dashboard and data

- Scan progress is **0–5 filtered positions**, and valid returns are **0–5 / 5**.
- The ultrasonic tab lists the five commanded-angle returns individually.
- The existing 13-slot packed array stores coarse samples at indices
  **0, 3, 6, 9, 12**; the eight unvisited slots stay zero/unknown. They are not
  eight failed measurements and are not interpolated into additional echoes.
- A completed five-point acquisition can report COMPLETE with five valid
  returns, PARTIAL with missing echoes/PWM faults, or NO RETURNS. This does not
  make the sparse profile valid for collision-free path planning.
- Width, object boundaries and side clearances remain unestablished. The GUI
  displays raw coarse points without claiming a precise outline or width.
- No new wire fields, shared state members or queue entries were added. Full
  telemetry remains **1022 meaningful bits / 128 bytes**. Existing locks protect
  packed data and actuator ownership.

To continue after inspection, clear the obstacle, wait for fresh forward range
above 25 cm and the other start checks, then press GP20 again. Each later
obstacle stop starts one new five-point sweep. Full-system has no five-second
run limit; GP21 is the local stop.

## Manual hardware check

Flash the updated full-system UF2 using BOOTSEL/RPI-RP2 and reopen the matching
dashboard. Keep wheels raised for the first check, the chassis level and the IR
sensors over black tape. Leave Auto scan OFF. Start with a flat box 40–60 cm
ahead, press GP20, then bring the box to roughly 23–24 cm. Observe wheel stopping
before **30 → 60 → 90 → 120 → 150 → 90 (center)**. Let the sweep finish; GP21
aborts it if needed. Confirm zero wheel targets and a stopped/disarmed robot
afterwards. Missing side echoes are valid test outcomes, not measured clear space.

The user has reported line following and stopping around 23–24 cm. The new
automatic angle sequence and physical scan duration have not yet been verified
on the robot. Host tests model the real acquisition task and navigation logic:
exact angle order, stationary ownership, STOP acknowledgement, valid/partial/
no-return scans, PWM-fault handling, cancellation before a next-angle write and
a two-second no-restart hold. Their simulated 1.31–1.93 s scan durations exclude
real echo latency, shaft motion and physical settling and are not hardware timing.
