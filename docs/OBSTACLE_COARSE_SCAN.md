# Obstacle stop → five-point coarse scan → targeted fine scan → remain stopped

**The current workflow adds Stage 2.** See [the complete two-stage startup and
test guide](TWO_STAGE_SCAN.md). The earlier coarse-only release is superseded.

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
5. A usable coarse region starts five fine medians at **5° spacing**, normally
   ±10° around the nearest valid coarse angle. End windows shift within 30°–150°.
   The sensor then returns to **90°** and normal forward acquisition resumes.
   The robot **disarms and stays stopped**. There is no line search,
   automatic detour or automatic restart after this coarse result.

### Three readings at each angle

This is already implemented in the current full-system firmware; no reflash is
needed to enable it. At each commanded angle the servo stays in position while
the sensor gathers **three valid echoes**, then stores the middle distance after
sorting them. For example **22, 80, 23 cm → 23 cm**, not the average. Samples are
cleared before the next angle so readings from different positions never mix.
The five coarse positions need **15 valid echoes**; five fine medians need
another **15 valid echoes**. Fine readings also have a five-attempt limit.

Invalid echoes are not treated as zero-distance measurements. The firmware can
retry up to **five total attempts at each angle** to obtain its three valid
echoes. With fewer than three, that position is published as unknown and the
result is partial (or no returns when every position is unknown). Existing
ping-spacing, servo-settling, local cancellation and stopped-wheel checks apply.

Regression tests execute the actual acquisition task with synthetic echoes at
all five angles. They cover all six orders of three distinct readings, a large
outlier, two invalid echoes followed by a valid median, and two valid echoes
that must remain unknown. Published medians are also checked through the C
binary encoder and the desktop decoder. This verifies software behaviour;
it does not measure physical distance accuracy or servo angles.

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

- Mission progress is **0–10 filtered positions**, with separate coarse and fine medians.
- The ultrasonic tab lists the five commanded-angle returns individually.
- The existing 13-slot packed array stores coarse samples at indices
  **0, 3, 6, 9, 12**; the eight unvisited slots stay zero/unknown. They are not
  eight failed measurements and are not interpolated into additional echoes.
- A completed five-point acquisition can report COMPLETE with five valid
  returns, PARTIAL with missing echoes/PWM faults, or NO RETURNS. This does not
  make the sparse profile valid for collision-free path planning.
- Width, object boundaries and side clearances remain unestablished. The GUI
  displays raw coarse points without claiming a precise outline or width.
- Revision 2 adds a targeted-scan flag, fine-window offset and five packed fine
  medians: telemetry is **1075 meaningful bits / 135 bytes**. The GUI still reads
  archived revision-1 frames. Existing locks protect packed data and ownership.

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

The user has reported line following and stopping around 20–23 cm, and physical
servo movement restored after correcting a loose connector. Uploaded logs show
five positions acquired in roughly 1.34 seconds during the earlier stationary-
servo incident; those logs do not validate physical sweep angles or settling.
Host tests model the real acquisition task and navigation logic:
exact angle order, stationary ownership, STOP acknowledgement, valid/partial/
no-return scans, PWM-fault handling, cancellation before a next-angle write and
a two-second no-restart hold. Their simulated 1.31–1.93 s scan durations exclude
real echo latency, shaft motion and physical settling and are not hardware timing.
