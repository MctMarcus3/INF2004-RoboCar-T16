# Obstacle bypass after the width probe

Mission image `firmware/robocar_full_system.uf2`. Code: `app_program/obstacle_bypass.c` (state machine),
`config/obstacle_bypass_config.h` (geometry and tuning), wiring in `navigation_logic.c` (`NAV_BYPASS`).
Switch: `ROBOT_OBSTACLE_BYPASS` (`robot_hardware.h`, on whenever the width probe is). With it at 0 the
probe publishes the width and stops, as before. The width probe itself is unchanged.

**Host-tested only (`tests/test_obstacle_bypass.c`). Not yet run on the car.**

## Route

```
             line (tape)
              |
              |      .--------.        look: facing the line, the sonar hears the box
              |      |  box   | <----  side at ~15 cm while it is still beside the car
              |      '--------'
              |                        u = sideways offset from the line
   lane  .....|.........[car]...       lane = near edge + 23 cm (car centre to box side)
              |          ^
            [car] ->-----'  side-step out, turn ahead, drive past the face
```

1. **Look** (standing): forward range. Nothing within 45 cm: the box has gone, line following resumes.
2. **Side**: the shorter side-step, using the probe's edge per side (tie within 1 cm: the right).
   Probe off: right, with a 12 cm edge assumed.
3. **Turn out 90°**, standing check that there is room for the side-step (step + 12 cm, or no echo).
   No room: turn 180° and try the other side once; no room there either: stop.
4. **Side-step** to the lane: edge + `BP_LANE_MM` (230) − where the probe left the car.
5. **Turn ahead**, room check, **drive** until the sonar is 6 cm past the box's front face (`BP_PEEK_PAST_MM`; 3 cm until 21 Nov, when the beam could miss past the front corner).
   The depth is neither measured nor guessed: the looks find where the box ends.
6. **Turn in 90° and look** at the box side. A reading up to 29 cm means the box is still
   beside the car: turn back, go 10 cm further, look again (at most 12 looks / 1 m).
   **Square-up (first look only).** At the first look the box side must be there. "Clear" there
   means the car is off square: on 21 Nov 19:19 it was about 15° off and the flat side bounced
   the ping away. The car then turns +10°, +20°, −10° and −20° from that heading and reads at
   each one. The shortest echo is the squarest heading, and the car keeps it as its new square.
   The sim showed why it doesn't stop at the first heading that echoes: near the front corner
   that heading was 10° wrong and the car brushed the box. If none of them echoes, the car
   turns back and the look still doesn't count as clear: it takes one normal step on.
   That reading is also the real gap to the box side. If the car has slid more than 1 cm closer
   than the lane, it first backs straight away from the box (it is facing it, up to 8 cm) to
   restore the lane. This needs no extra turn. (The servo can't do this look: the head only
   swings about 25–30°, and the box side only echoes within about 20° of square.)
7. **First clear look**: the box ends somewhere behind the sonar, possibly just behind it. Going
   straight in from there, the car's side (8 cm half-width) could clip the back corner. So it
   turns back, steps another 12 cm (`BP_PAST_MM`, half width + 4 cm), and looks again.
   This confirming look stops 10° short of square, angled forward and away from the box. The
   box side still echoes 10° off square.
8. **Second clear look in a row**: the whole car is past the box. If the confirming look sees
   the box after all, the steps simply carry on. From that heading (80°), it drives **straight
   in** to the line. The 10° forward tilt means a few degrees of turn error tilting the car back
   toward the box can't swing its side into the corner (sim: 4 % uneven turns, ~4° per look).
9. **Tape**: each IR sensor's first dark reading (2 ticks) on the way in counts, from the start of
   the drive (21 Nov 18:46: the tape came under the IR much earlier than estimated, was ignored
   as "too early", and the car drove over it; with one line on the track the first tape is taken).
   The two line sensors (checked on the dashboard 21 Nov): **"Right IR" is the middle module**,
   on the car's centre line, and "Left IR" is the module 3.5 cm (`BP_IR_SPACING_MM`, measured)
   to the car's physical right. Unless the car is square to the tape, one reaches it first, by
   D / tan(A) for a crossing angle A (6 mm at 80°). Which one is first gives the direction; the
   gap gives the angle, so the final turn takes out the heading error built up so far. If only
   one sensor crosses, the commanded 80° is used.
10. **Creep** until the axle is over the tape centre, then **turn by A** onto the line, so the
    car ends **centred on the tape with the middle sensor over it**: how the line follower rides
    ("Right IR" only = straight on; the other sensor makes it steer). (21 Nov run: it handed
    over with the other sensor on the tape; the follower steered, the tape ended up between the
    sensors and the line was lost.)
11. **Verify** standing: the middle sensor ("Right IR") must read dark (3 ticks within 0.6 s). If not, a search
    turns +20° and then −40°, stopping as soon as the middle sensor reads the tape. If the search ends
    with only the other sensor on the tape, it hands over anyway. ±20° swings the IR about 4 cm
    either way (21 Nov: the last turn left the car square to the line but ~2 cm beside it, and
    the earlier ±8° just missed). Then line following resumes (`NAV_FOLLOW`); after a search it
    takes over at up to ~15° to the line.

**Tape needed past the back of the box:** the car ends on the line about 20–25 cm past it (sim).
Leave about 15 cm more beyond that, so the IR (12 cm ahead of the axle) and the line follower
have tape to follow.

Every failure stops the car (`is_running` 0) with a reason. GP21, a safety stop or a motion fault
abort it as for the probe. The whole bypass is limited to 150 s.

Turns use the probe's learned 90° command (starts at 83°, `WP_TURN_90_DDEG`) and its odometry
scale. The compass is not used. Turns: 6 (out, ahead, first clear look, back, confirming look,
onto the line), plus 2 for each look that still sees the box. A box 10–20 cm deep takes 1–2
such looks, so 8–10 turns and about 35–45 s.

## Motion gate

While `bypass_active` is set, `task_motion.c` replaces the 25 cm forward gate with
`obstacle_bypass_motion_ok()`. That allows on-the-spot turns up to 180° at probe turn speed, and
forward drives up to ~1.1 m at probe drive speed that need a fresh range above 10 cm (no echo is
fine). Every leg starts only after a standing reading showed room for all of it.

## Log records

The bypass sends a few records per run, only after the probe's records are out. They are five
`command_outcome` items on operations 50..54 (even records) and 55, 56, 60..62 (odd), in the probe's layout (the operation field is 6 bits: 64+ was lost, so no bypass lines reached the dashboard before 21 Nov 18:30). The dashboard (Debug logs,
`obstacle_bypass`) and `telemetry_gui/obstacle_bypass_status.py` decode them. They also go to USB
as `[BYPASS] kind=…`.

| kind | when | a / b / c / d |
|---|---|---|
| 0 setup | at the start, before 1 | 90° turn command (0.1°) / odometry permille / start offset (d = 0) |
| 0 square-up | first look read clear | heading offset tried (0.1°) / reading / limit / try 1–4, 9 = kept (flag: echo) |
| 1 start | after the first look | side-step / face range / first look position / near edge (flag: probe edges) |
| 2 no room | a room check refused a leg | needed / reading / state (flag: trying the other side) |
| 3 look | each look at the box side | position past the start / reading / limit / look number, +100 on the confirming clear look (flag: box still there) |
| 4 tape | IR crossed the tape | driven in to the first sensor / expected / angle 0.1° (900 = square, 0 = not measured) / forward-side sensor's crossing minus the other's, mm |
| 5 done | back on the line, or box gone | reason / seconds / lane offset / position (flag: search used) |
| 6 failed | stopped | reason / state / position / lane offset |

Lengths are mm. "Position" is the axle's odometry estimate along the line.

## What to look for on the car

- **Side**: the dashboard L/R from the probe. The bypass takes the smaller one (`start ·
  going round on the right/left`).
- **First turn out** should be square to the line. The side-step should end with roughly
  15 cm between body and box.
- **Looks**: the first look should always say `box side still there` at about 15 cm. If it
  says clear, the square-up lines follow. The kept offset tells you how far off square the car was. Expect one
  more look per 10 cm of box depth, then `clear` (one more step) and `clear again` (straight in).
  A blocked reading well under 15 cm means the car slid toward the box; it then backs off
  (one extra drive, no turn).
- **Tape record**: the angle should be close to 80°, with the two IR crossings a few mm apart.
  Further off means the turns so far drifted by that much; the final turn corrects it.
- **End**: the car stands on the line past the box with one IR on the tape, then follows on. A
  `needed the small search turns` note means the final turn was a few degrees off.
- Keep a hand on GP21 for the first runs: the gap to the box is about 5–7 cm at the tightest point
  (the look turns beside the box). It shrinks by however far the car slides.

## Tuning (`config/obstacle_bypass_config.h`)

| Constant | Default | Change if |
|---|---|---|
| `BP_LANE_MM` | 230 | clearance too small/large; must stay ≥ swing 170 + 20 |
| `BP_PEEK_STEP_MM` | 100 | smaller: rejoins sooner after the box, more turns; larger: fewer turns |
| `BP_PAST_MM` / `BP_IN_TILT_CD` | 120 / 10° | body clearance at the box's back corner on the way in; less = less tape needed |
| `BP_PEEK_BAND_MM` | 150 | something else beside the line reads as "box still there" |
| `BP_SEARCH_CD` | 2000 | final verify often fails (bigger: finds the tape further off, ends more crooked) |
| `BP_DEFAULT_EDGE_MM` | 120 | probe off |

## Host tests

`tests/test_obstacle_bypass.c` (build line in `tests/Makefile`, also in `tools/run_host_tests.py`) runs the
bypass against a sim car, with the probe's model plus box depth, sonar on any square face, a
drive or turn stopped part way, and a body/box gap check on every tick. It covers:

- boxes 10.5 / 16.2 / 20 cm, depths 8–45 cm, and off-centre boxes (it picks the shorter side);
- edges 2 cm short, car 2.5 cm off the tape, turn slip ±5 % and 4 % uneven, 8 mm slide per turn,
  4° start error with sonar noise, a final turn 6° off, and a final turn that slides the car
  2.5–3.5 cm either way (search);
- a wall on one side (it goes the other way), walls on both sides, no tape, a box 1.4 m deep,
  and the box removed;
- four whole missions through `navigation_logic.c`: line follow, width probe, bypass, then line
  following again past the box.

Result: every run ends on the tape past the box with one sensor over it, within ±4°, 15–40 cm
past the back of the box (mostly 20–25 cm). The gap to the box is ≥ 5 cm nominal and ≥ 3.6 cm
with extreme slide.

Build (from `tests/`, MSYS2 UCRT64 gcc):

    gcc -std=c11 -Wall -Wextra -Wpedantic -Werror -O2 -I../app_program -I../config -Istubs test_obstacle_bypass.c ../app_program/obstacle_bypass.c ../app_program/width_probe.c ../app_program/fixed_math.c ../app_program/navigation_logic.c ../app_program/motion_plan.c ../app_program/obstacle_profile.c ../app_program/barcode_decode.c ../app_program/robot_values.c -lm -o t.exe

`telemetry_gui/test_obstacle_bypass_status.py` checks the record decoder.

## Known limits

- The sim has no wheel slip on drives and no curved line. A tape line within ~10 cm of the expected
  crossing point would be taken as the line.
- The look relies on the box side giving a square echo (a flat side parallel to the line).
  A round or angled box may read clear early; the second, confirming look 12 cm further on is
  the only check against that.
- If the probe failed, there is no bypass: the car stops with the probe's reason, as before.
