# Adaptive obstacle scan, bypass and line recovery (Buddy 5)

Mission image `firmware/robocar_full_system.uf2`, SHA-256 `899f6639…b1ce` (see `validation/firmware_manifest.json`).
**Host-tested only. Nothing in this document has been run on the robot.**
GP20 starts the mission, GP21 stops it; the dashboard only displays.

Code: `app_program/scan_profile.c` (echo statistics, scan order, profile),
`app_program/avoid_logic.c` (state machine), `config/bypass_config.h`
(geometry and tuning). Set `ROBOT_ADAPTIVE_BYPASS=0` to get the earlier
behaviour back (width sweep, then the fixed-distance bypass).

## 1. What the HC-SR04 can and cannot tell here

Bench results already in this repository (HANDOFF_WIDTH_SWEEP.md, 11–12 Nov):

- **A flat face reflects like a mirror.** While the sonar stands in front of
  the face it hears the perpendicular echo at every head angle that keeps the
  face normal inside the beam. That is the "echo from straight ahead while the
  servo points left or right" you saw. The angle at which the echo drops out
  therefore shows the **beam**, not the object: moving the box 5 cm sideways
  did not move the drop-out.
- **The head turns far less than its command.** Commanded 30 / 150 gave about
  19° right / 28° left (photo estimate). A commanded angle is never treated as
  the direction of the reflecting point, and the head cannot face sideways.
- Edges only show up when the **sensor itself moves sideways** past them (the
  hand-slide test: the reading changes within about 0.5–2.5 cm of the edge).

Consequences for the design:

| Question | From the stopped scan | Where it really comes from |
|---|---|---|
| Is something there, how near? | Yes, reliable (±1 cm) | stopped scan |
| Is a second object close on one side? | Yes, if it returns an echo | stopped scan |
| Width | **Unresolved** on this car (see 2.3) | not needed for the bypass |
| Where is the near edge? | No | sideways steps + looks ahead (bracket) |
| Where does the obstacle end? | No | steps alongside + looks across (bracket) |

A different test distance does not fix the stopped-scan width: the repository
already has the 50 cm and 100 cm scans, and all thirteen bearings returned the
face range. Use **20–25 cm** (where the mission stops anyway). Nearer than
about 12 cm the car cannot turn on the spot and will first back up one or two
short steps.

## 2. Scanning and profiling

### 2.1 Sequence and timing

1. **Coarse:** commanded 30, 60, 90, 120, 150.
2. **Fine:** the 10° bearings between any coarse pair that touches the
   obstacle echo; then the 5° neighbours of the nearest return and the 5°
   midpoint of each drop-out.
3. **Retry:** one more batch at any bearing that came back unusable.

At each bearing the head settles for 180 ms + 4 ms per commanded degree
moved (the mission scan used 60 + 2, which pinged while the head was still
moving), then takes up to five pings 60 ms apart. A scan batch may end after
three echoes within 2 cm. The car is stationary throughout (no batch is taken
while the wheels move). Typical scan: 15–17 bearings.

### 2.2 Confidence of one batch

| Batch | Meaning |
|---|---|
| `ECHO` | three or more echoes agreeing within max(3 cm, 8 %), no misses |
| `ECHO_LOW` | a median exists, but echoes disagree or some pings were lost |
| `NO_RETURN` | all five pings were clean no-returns (tentative, never "free space") |
| `UNKNOWN` | faults, or fewer than three echoes: retried once, then left unknown |

### 2.3 Profile

- **Nearest surface** (measured): smallest confident median, with the
  commanded bearing at the middle of the nearest returns.
- **Echo extent**: bearings whose range matches the nearest (same mirror echo)
  or is slightly longer (corner echo).
- **Each side**, beyond the echo: `not observed`, `echo to the travel limit`
  (nothing known beyond), `quiet` (only clean no-returns), `far` (a farther
  surface), or `BLOCKED` (a separate return within 45 cm).
- **Confidence**: high / medium / low from how many bearings agree and whether
  both sides were observed.
- **Width**: an upper bound is given only if *both* drop-outs lie clearly
  outside the calibrated mirror beam (`AVOID_BEAM_HALF_DEG` + 5°). Then each
  edge lies inside its drop-out bearing and, for a flat face square to the car
  at range *d*:

      width ≤ d · (tan θ_left + tan θ_right)

  Assumptions: flat face, square to the car, head angles converted with the
  photo-estimated travel, beam half-angle measured. With 19° / 28° of head
  travel against a beam of about 22°, the condition can never be met on this
  car, so **width is reported as unresolved**. The code path is tested with a
  hypothetical 60° head (`test_scan_profile_wide`).

The assignment's profiling items are therefore delivered as: location and
closest point from the scan; near edge and length as **measured brackets**
found while passing (section 3); left/right "clearance" as evidence classes
plus a direct forward measurement of the chosen side; width only when its
assumptions hold. The bypass does not need the width.

## 3. Bypass: probe and extend

The route is a rectangle whose sides grow until a look shows the next lane
empty. Because the head cannot face sideways, the car turns on the spot to
aim the sonar squarely, which is also the next turn of the route if the look
is clear. There is **no reversing**, except one or two 6 cm steps when the car
stopped too close to turn.

```
            line                         y = sideways offset from the line
             |      far end              x = distance past the stop point
        .----+----.<-- looks across (facing the line) every 12 cm:
        |obstacle |    blocked -> turn back, go on; first clear at x_c,
        '----+----'    then go to x_c + 130 mm and look again -> cross
   edge -->  |<- y ->  looks ahead (facing the original heading):
             |         blocked at y -> step out; first clear at y_c,
           [car]       then go to y_c + 200 mm and look again -> go
```

- **Sideways leg.** First step 100 mm, later steps 60 mm. A look ahead is
  *blocked* if two or more echoes lie within the known face distance + 15 cm.
  The first clear look at offset *y_c* means the sonar axis is past the edge,
  so the edge lies in (last blocked offset, *y_c*]. The car centre then goes
  to *y_c* + `AVOID_LANE_MM` and looks again from the lane itself.
- **Alongside leg.** First look across at face + 130 mm, then every 120 mm.
  *Blocked* if two or more echoes lie within the way back to the line plus
  23 cm beyond it. The first clear look at *x_c* means the obstacle ends
  behind the sonar axis; the car goes on to *x_c* + `AVOID_BODY_PAST_MM`
  (half width + margin) so its whole body is past, and looks again.
- **A clear look needs two full batches** of five with no echo inside the
  lane (at most one fault, at least four far or clean no-return pings each).
  One missing echo is never clearance; an unresolved look is treated as
  blocked after three batches.

Geometry used (true mm; see section 7 for what is measured):

| Quantity | Formula | Default |
|---|---|---|
| Swing radius | √(max(front, rear)² + half width²) | 170 |
| Lane (car centre to obstacle) | max(half width + 50, swing + 30) | 200 |
| Body past the far end | half width + 50 | 130 |
| Room needed for a step of length L | measured range ≥ L + (front − sonar offset) + 78 | L + 150 |
| Too close to turn | sonar offset + range < swing + 30 | range < 12.2 cm |
| Line expected on the way back | sideways offset − IR offset | y − 60 |

Odometry is true mm = 0.86 × encoder mm (11 Nov hand push). Turns use the
compass heading relative to the heading at the obstacle stop (as the width
sweep does), with the encoder turn (830 planner units per 90°) only if the
compass was not valid at the stop.

### Choosing a side

1. A side the scan shows **blocked** is out. Both blocked: stop.
2. An **observed** side (quiet or far) is preferred to one about which
   nothing is known. "Not observed" and "echo to the travel limit" are never
   treated as clear.
3. A tie goes right. *The shorter side cannot be told from the stop position
   with this sensor*; the car keeps the route short by taking the smallest
   offset each look allows, not by ranking sides.
4. Whichever side is chosen is **measured directly**: after turning to face
   it, the forward range is the free space on that side. It only has to be
   enough for the next step; a larger free space does not make a side
   preferred. Too little: that side is given up and the other tried once.
5. An obstacle wider than `AVOID_LATERAL_MAX_MM` on one side also switches
   side once; then the mission stops.

## 4. State machine

Navigation states `SCAN` (assess, scan, plan), `BYPASS` (legs and looks) and
`RECOVERY` (line) are shown as before; the bypass state is reported
separately. F = live forward range, S = settled sonar batch, E = encoders,
C = compass, L = IR line sensors.

| State | Motors | Sensors | Leaves when | Limit / failure |
|---|---|---|---|---|
| ASSESS | stop | F | range ≤ 35 cm → SCAN; open for 0.5 s → continue | no range 2.5 s → stop |
| SCAN | stop | S | all bearings sampled → PLAN | no batch 3 s → stop |
| PLAN | stop | – | continue / reverse / side / stop | unusable scan: one repeat |
| REVERSE | 6 cm back | E | done → SCAN | 2 steps, then stop |
| TURN_OUT, TURN_AHEAD, TURN_IN, TURN_BACK, TURN_ALIGN | rotate on the spot | C or E | within 3° (2 corrections) | 7 s, compass lost 0.5 s, off by > 10° → stop |
| LATERAL | forward step | F, E | step done → TURN_AHEAD | no room → other side; no range → stop |
| PEEK_AHEAD | stop | S | blocked → step out; clear → lane, then ALONG | offset > 50 cm → other side / stop |
| ALONG | forward step | F, E | step done → TURN_IN | something ahead → step out |
| PEEK_IN | stop | S | blocked → TURN_BACK; clear → +13 cm, then CROSS | travel > 1.2 m → stop; blocked twice from beyond the line → stop |
| CROSS | forward | F, E, L | line seen twice in the window → LINE_CREEP | blocked → stop; not seen → align and search |
| LINE_CREEP | 6 cm forward | F, E | done → TURN_ALIGN | no room: turn where it stands |
| LINE_VERIFY | stop | L | line on 5 consecutive samples → hand over | not seen 0.6 s → search |
| LINE_SEARCH | ±15°, ±30° turns, one 4 cm creep, repeat once | C/E, L | sighting, then the stationary check | exhausted → stop |
| DONE / FAILED | – / stop | – | line following resumes / mission stops | reason reported |

Whole bypass: 14 looks, 180 s. Every failure stops the wheels, releases the
head, ends the mission (GP20 restarts) and reports a reason. Nothing blocks:
each state is one 20 ms step of the navigation task, so telemetry, the
watchdog and GP21 keep running.

## 5. Safety rules: kept and changed

Kept: GP21 / STOP, the control-epoch check, IMU impact stop, encoder, servo,
sonar-enable and task-freshness watchdogs, the 500 ms blocked-move failure,
stall detection, duty caps (the slow-move caps the sweep used), forward range
freshness (300 ms) for every leg, and the normal 25 cm gate whenever the
bypass is not active.

Changed, only while a bypass guard is set by navigation (`avoid_guard`):

| Guard | Motion gate allows | Forward range |
|---|---|---|
| HOLD (looks, scan) | nothing | not required (head held; as the existing scan state) |
| PIVOT | equal-and-opposite wheels only | not required: the car turns toward the obstacle it is passing, which reads 8–15 cm |
| LEG | one forward distance step | fresh range > 11 cm, **or** three clean no-returns in a row ("nothing in range") |
| REVERSE | one reverse ≤ 90 encoder mm | not required (the sonar cannot see behind) |

Two points to review before trusting it on the floor:

1. **Legs run closer than 25 cm.** A leg starts only if a standing
   measurement shows room for its whole length plus 15 cm, so a fixed object
   cannot be reached; navigation stops the leg at 12 cm, the watchdog stops
   the mission at 10 cm. Without this the sideways leg alone needs about
   70 cm of free floor. A moving object gets less warning than at 25 cm.
2. **"Nothing in range" lets a leg move.** Open floor returns no echo, and
   the alternative is a bypass that only works next to walls. A disconnected
   echo wire looks the same, but the sonar has just produced the obstacle
   echo and the scan. Line following itself still requires a valid range, so
   after the hand-over the car stops if nothing at all is in range ahead
   (existing behaviour, unchanged).

## 6. Line recovery and its limits

On the way back the car expects the line after (sideways offset − IR
offset). A sighting on two consecutive samples inside the window
[expected − max(80 mm, 30 %), expected + 150 mm] stops the car; it creeps
6 cm to put the axle on the line, turns to the original heading and must then
see the line on five consecutive samples while standing still. Otherwise the
bounded search runs, and if that fails the mission stops with "line not
found".

**Limits.** Two digital IR sensors cannot identify *which* line they see.
The car accepts the first line that is (a) at the dead-reckoned place,
(b) crossed while heading back toward the original line and (c) still under
the sensors after turning to the original heading. So:

- a second line parallel to the route and nearer than the window start is
  ignored and flagged ("a line was crossed before the expected point");
- a line or junction **inside** the window is indistinguishable from the
  original and will be taken;
- rejoining on a curve, at a junction or on a barcode leaves the car on *a*
  line, heading roughly along the original direction, with no proof it is
  the same segment. Barcodes seen during the bypass are not acted on;
- odometry error grows with every turn; the window absorbs about ±8 cm.

Place obstacles on a straight stretch with no other line within about 20 cm
of the route on either side and at least 40 cm of straight line beyond.

## 7. What you must measure

All in `config/bypass_config.h` unless noted. Defaults are estimates already
in the repository, not calibrated values.

| Constant | Default | Measure |
|---|---|---|
| `AVOID_BODY_FRONT_MM` | 150 | wheel axle to the front-most point (sonar head included) |
| `AVOID_BODY_REAR_MM` | 50 | axle to the rear-most point (castor, battery, wires) |
| `ROBOT_BODY_WIDTH_MM` (`robot_hardware.h`) | 160 | widest part of the car |
| `AVOID_SWING_MM` | 170 | recompute √(max(front, rear)² + (width/2)²); the build fails if too small |
| `AVOID_IR_FORWARD_MM` | 60 | axle to the IR line sensors |
| `AVOID_HEAD_RIGHT/LEFT_PHYS_DEG` | 19 / 28 | real head angle at commanded 30 / 150 (`docs/servo-angle-template.svg`) |
| `AVOID_BEAM_HALF_DEG` | 22 | square to a wall at 20–25 cm: head angle at which the echo is lost |
| `AVOID_TURN_90_DDEG` | 830 | only for encoder turns: planner units that give a real 90° |
| `SWEEP_SENSOR_FORWARD_MM` (`width_sweep.h`) | 78 | measured 75–80 (11 Nov) |
| `SWEEP_ODOMETRY_PERMILLE`, `SWEEP_CHASSIS_TURN_SIGN`, `SWEEP_IMU_LEFT_SIGN` | 860, −1, 1 | bench values from the sweep; recheck if motors or IMU are remounted |

Smaller front / rear overhangs shrink the swing radius and so the lane: the
sideways space needed falls by the same amount.

**Floor space needed (estimates from the geometry, not measured):** beside
the line on the bypass side, about (near-edge offset + 0.5 m); beyond the far
end, about 0.45 m of line; on the far side of the line where the car rejoins,
0.23 m; behind the car, none (12 cm if it has to back up).

## 8. Dashboard

Overview page, card **Obstacle bypass / line recovery · mission**:

| Row | Kind of value |
|---|---|
| Bypass / recovery state; Decision · side; Stop reason / last event | reported state |
| Profile confidence | none / low / medium / high |
| Nearest surface | **measured** (cm, commanded head angle) |
| Width | "unresolved", or "≤ N cm · **estimate** (upper bound)" |
| Side evidence | evidence class per side, never a clearance |
| Near edge; Obstacle length | **measured bracket** (last blocked – first clear), or "still looking" |
| Car position | odometry **estimate** |
| Last look | lane, blocked / clear / unresolved, nearest echo |

Anything not reported shows "— unavailable"; a report older than 6 s during a
bypass shows "report stale". The same items go to the log
(`tools/mission_analyse.py` prints them as `BYPASS` lines). They travel on the
existing `command_outcome` diagnostic (operations 33–39 and 57–59), so the
telemetry format is unchanged; navigation fault 54 means "bypass stopped, see
the reason".

## 9. Validation

### Software (done)

| Test | Covers |
|---|---|
| `test_scan_profile`, `test_scan_profile_wide` | batch confidence, looks (isolated miss ≠ clear), scan order, retry, side evidence, one edge only, width unresolved / upper bound |
| `test_avoid_logic` | motion gate per guard, status words, continue / stop / reverse / side, unobserved side, two-batch clear, stale range, compass lost, limits, STOP |
| `test_adaptive_bypass` | real navigation core + real motion planner around simulated boxes 100–380 mm wide, 20–450 mm long; open floor; encoder turns; missing echoes; walls; oversize obstacles; obstacle removed / pushed close; lost line; second line; silent sonar; STOP |
| `test_probe_perception` | real perception task on a fake clock: settle time, one batch per request, nothing while rolling or after STOP, recentre, "nothing in range" |
| `telemetry_gui/test_bypass_status.py` | decoder against the firmware's own output, wording, dashboard card |

The simulation uses a sonar **model** (mirror echo within 22°, corner echo
within 10°). Real cardboard, round or tilted obstacles, floor echoes, wheel
slip and compass disturbance near the motors are not in it.

### Physical (to do, in this order)

Keep a hand on GP21. Record every run:

    telemetry_gui/.venv/bin/python tools/sweep_record.py --broker <broker-ip> --out validation/adaptive-bypass/<name>.jsonl --seconds 300
    telemetry_gui/.venv/bin/python tools/mission_analyse.py validation/adaptive-bypass/<name>.jsonl

1. **Measure** the values in section 7, edit, rebuild (section 10).
2. **Wheels off the floor.** Flash the mission image. Line strip under the IR
   sensors, nothing within 40 cm ahead, GP20: wheels run. Bring a box to
   20 cm: wheels stop; the head visits 30…150 and then intermediate angles;
   the card shows the nearest surface and a side. The first turn then times
   out (the compass does not move) and the card shows *STOPPED · Turn timed
   out*. Press GP21 at another moment and check it stops at once.
3. **Stopped-scan repeatability.** Same setup, 5 runs without touching
   anything: nearest surface within ±1 cm; width "unresolved" every time.
4. **First floor run.** Straight line, empty cardboard box 12.5 cm wide and
   about 20 cm deep, square and centred on the line; 70 cm clear on both
   sides, 60 cm of line beyond, nothing else within 2.5 m is required. Start
   60 cm before the box. Watch the first turn: it must be a right angle
   within about 5°. If not, stop and fix the turn (compass sign, or
   `AVOID_TURN_90_DDEG`) before anything else.
5. **Expected:** stop at 20–25 cm; scan about 10 s; 2–3 sideways looks; 3–4
   looks across; rejoin beyond the box and keep following. About 1–1.5 min.
   Pass: no contact, car on the line past the box, card shows a near-edge
   bracket containing 6 cm and a length bracket containing the box depth.
6. **Then, one at a time:** 21.5 cm box; box 3 cm off-centre each way; two
   boxes end to end (long); a second box 28 cm to one side (expect the other
   side); boxes on both sides (expect *No side with enough room*); take the
   box away after the stop (expect *continue*); cover the line beyond the box
   (expect *Line not found*, car stopped); GP21 while alongside.
7. **Note for each run:** which side, real clearance to the box at the
   closest point, where the car met the line, and any stop reason.

## 10. Build and flash

    make -C tests -B all syntax PICO_SDK_PATH="$PICO_SDK_PATH"
    telemetry_gui/.venv/bin/python tools/run_host_tests.py
    mkdir -p build_make/mtkernel_3/lib/libtm/sysdepend/pico_rp2040/usb
    make -C build_make -j8 SMP=1 CONSOLE=usb_cdc WIFI=cyw43 WIFI_JOIN=1 WIFI_NETIF=1 WIFI_DHCP=1 WIFI_DNS=1 WIFI_UDP=0 WIFI_TCP=0 BUDDY1=1 MQTT_MANUAL_TEST=0 LINE_FOLLOW_TEST=0 EXE_FILE=robocar_full_system PICO_SDK_PATH="$PICO_SDK_PATH" HOST_DEVELOPER_DIR="$(xcode-select -p)"
    telemetry_gui/.venv/bin/python tools/publish_firmware.py

Flash **`firmware/robocar_full_system.uf2`** by hand (BOOTSEL, drag and drop).
Restart the dashboard so it loads the new card. The bench image
(`robocar_mqtt_bench.uf2`) keeps the width sweep and has no bypass.

## 11. Known limits

- Not run on the robot. Timing, turn accuracy and echo behaviour are from
  models and earlier bench notes.
- A smooth face angled more than about 20° to the sonar may return nothing;
  a look can then read clear while the obstacle is there. The step-room rule,
  the 12 cm leg stop and the IMU impact stop are the remaining protection.
- Looks use the forward bearing only; the head's diagonal bearings are not
  used during the bypass.
- If no side works the car is left where it stood, possibly facing sideways.
- A single missing echo while **following** the line still stops the mission
  (existing rule, outside this work).
- `tests/test_width_sweep` was already failing before this work (assertion at
  line 219, from the uncommitted compass-turn changes to the sweep); it is
  not touched here.
