# Mission obstacle bypass (width sweep + line recovery)

> **Superseded** by [the adaptive bypass](ADAPTIVE_BYPASS.md), which is what
> `firmware/robocar_full_system.uf2` now runs. This page describes the earlier behaviour,
> still available by building with `ROBOT_ADAPTIVE_BYPASS=0`.

`firmware/robocar_full_system.uf2` (12 Nov 2026). GP20 starts the mission;
the dashboard only shows telemetry and diagnostics (no remote motion).

## Sequence

1. **Follow the line** (`NAV_FOLLOW`, two IR sensors on GP2/GP6).
2. **Stop** when the forward sonar reads 25 cm or less (`NAV_OBSTACLE_STOP`).
3. **Width sweep** (`NAV_SCAN`, `width_sweep.c` in mission mode). It's the same
   sweep as the bench "Scan while stopped": two angled reverse passes, edges
   and calibrated width published in telemetry. The robot returns to where it
   stopped. Mission mode stops on GP21/STOP, safety stop, motion, encoder,
   servo or IMU faults and the 60 s cap, but not on Wi-Fi/broker loss.
4. **Bypass** (`NAV_BYPASS`, `navigation_logic.c`) around the **nearer
   measured edge** (ties go right):
   - turn 90 deg toward that side;
   - drive sideways edge offset + 8 cm (half body) + 7 cm margin;
   - turn back to the original heading;
   - drive forward: sonar-to-face distance + 7.8 cm (sonar to axle) + 20 cm
     (assumed box depth) + 20 cm (turn clearance);
   - turn 90 deg back toward the line;
   - drive back until the IR sensors see the line twice in a row (at most
     the sideways leg + 15 cm);
   - creep 6 cm so the axle is over the line;
   - turn 90 deg onto the line.
5. **Line recovery** (`NAV_RECOVERY`): needs 4 line readings in a row, then
   hands back to line following. If the line isn't found it searches ±20 deg,
   then stops with a fault after 5 s.

Distances are converted to encoder mm (true = 0.86 x encoder), and turns use
the physical direction (`SWEEP_CHASSIS_TURN_SIGN`, since a planner "left"
turns this car right). Every leg keeps the normal forward-range gate: motion
stops if anything is within 25 cm ahead (15 cm while turning). If no edge is
found, or the sweep aborts, the mission stops (`NAV_FAULT`).

## Why did it stop? (stop evidence)

The mission reports every stop on the `command_outcome` diagnostic (opcode 3):
operation 8 + watchdog/GP21 stop reason (encoder invalid > 300 ms, IMU impact,
range invalid/stale, too close, ...), 24 + how a mission sweep ended (refused
or aborted, and why), and 40-53 for the navigation check that faulted (no
edge, line not found, motion failed, ...). Record a run and read it with:

    telemetry_gui/.venv/bin/python tools/mission_analyse.py validation/width-sweep-bench/<file>.jsonl

A split-second invalid encoder sample no longer stops the mission (wheels
still stop while it is invalid); only one lasting over 300 ms does.

## Constants to check on the robot

In `app_program/navigation_logic.c`:

| Constant | Value | How to check |
|---|---|---|
| `BYPASS_TURN_90_DDEG` | 830 | the first bypass turn should be a right angle; if it over- or under-turns by X%, scale this |
| `BYPASS_IR_TO_AXLE_MM` | 60 | measure from the IR sensors to the wheel axle |
| `BYPASS_HALF_BODY_MM` / `BYPASS_MARGIN_MM` | 80 / 70 | half the body width; clearance to the box |
| `BYPASS_DEPTH_MM` | 200 | deepest obstacle expected (the sonar can't see depth) |
| `BYPASS_TURN_CLEAR_MM` | 200 | body corner swing in a turn + margin |

## Track test

- Straight line with the box on it, square to the line.
- Space: about 90 cm behind the stop point (sweep), about 35 cm beside the box
  on each side, and about 70 cm of line beyond the box.
- Put the robot on the line about 60 cm before the box, keep the dashboard
  open for telemetry, press GP20, and keep a hand near GP21.
- Expected: stop at about 20-25 cm, sweep (about 40 s), go around the nearer
  side, rejoin the line past the box and keep following it.

## Host tests

- `tests/test_mission_bypass.c` simulates the bypass with the real planner and
  the bench motion errors: 10 / 12.5 / 21.5 cm boxes offset either way. It
  checks the side choice, that the body never touches the box, and that the
  robot ends on the line with its heading along it, past the box.
- `tests/test_width_sweep.c` adds mission mode: it runs with Wi-Fi and the
  broker down, and GP21 aborts it.
- The head-scan tests (`test_diagnostic_scan*`, `test_sonar_gate`,
  `test_navigation_integration`) build with `ROBOT_WIDTH_SWEEP=0`, the
  head-scan configuration they cover.
