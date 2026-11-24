#ifndef ROBOT_WIDTH_PROBE_CONFIG_H
#define ROBOT_WIDTH_PROBE_CONFIG_H
/* Obstacle width probe (app_program/width_probe.c, docs/WIDTH_PROBE.md).
 *
 * The car side-steps (turn 90, drive, turn back square) and pings straight
 * ahead after every step. A flat face reflects like a mirror, so the echo
 * stays at the face distance until the SONAR ITSELF has moved past the edge.
 * Each edge is bracketed by halving the step until the bracket is small.
 *
 * Lengths are TRUE millimetres unless they say "encoder". */

/* ---- Calibration (change these from bench results) --------------------- */
/* True mm per 1000 encoder mm. 860 = 11 Nov hand-push measurement. CHECK:
 * command a 500 mm MOTION_DISTANCE on the floor and measure it with a tape. */
#ifndef WP_ODOM_PERMILLE
#define WP_ODOM_PERMILLE 860
#endif
/* Planner turn command (0.1 deg units) that gives a physical 90 deg turn
 * (existing bench value). Every turn is undone by an equal and opposite
 * turn, so an error here only shortens the sideways step by 1 - sin(angle)
 * (about 1.5 % at 80 or 100 deg); the car still ends up facing the box. */
#ifndef WP_TURN_90_DDEG
#define WP_TURN_90_DDEG 830
#endif
/* Uneven turns, 20 Nov (new room): every run ended with the car ~11 deg
 * clockwise (seen from behind; the IR 2.4 cm right of the tape, 122 mm ahead
 * of the axle). A run has ~14 moves, each one right and one left turn, so the
 * right turns came out ~0.8 deg (~0.9 %) bigger than the left ones. The heading
 * built up through the run, so side 2 (the car's LEFT, measured second) was
 * pinged turned toward the box and read ~3 cm long on the 20 cm box (side 1
 * was within 0.5 cm).
 * Trim: planner-positive turns are commanded this many permille shorter and
 * negative turns this many permille longer (a negative value does the
 * opposite). Every probe turn is trimmed: side-steps, turn-check fixes and
 * re-find steps.
 * Field result, 20 Nov: +4 and -3 gave the SAME end (IR 6.1 cm right of the
 * tape) and the same width (23.4 / 23.2 cm for 20.1); the earlier trim-0 run
 * ended at 2.4 cm. The end offset does not follow the trim, so it is mostly
 * a sideways shift, not turn bias, and one IR reading cannot separate the
 * two. OFF (0) until rotation is measured separately (IR and the rear of
 * the car against the tape).
 * Effect: positive turns this many permille shorter, negative ones longer. */
#ifndef WP_TURN_TRIM_PERMILLE
#define WP_TURN_TRIM_PERMILLE 0
#endif
/* How far past the true edge the sonar is when its reading first counts as
 * "off the face". Width = raw span - 2 * this. CALIBRATE with a box of known
 * width W: offset = (raw span - W) / 2, using the median of 5 runs. The raw
 * span is published in the diagnostic DONE event. Hand-slide test (11 Nov):
 * the echo starts to rise 1-6 mm past the edge and jumps 20-26 mm past it. */
/* Field calibration (18 Nov, 16.2 cm box at 19-21 cm): the sonar beam keeps
 * catching the corner well past each edge. Clean runs gave raw spans 28.0,
 * 26.8, 32.2, 32.2 cm (mean 29.8) -> offset (29.8 - 16.2) / 2 = 6.8 cm.
 * Single runs vary about +-3 cm. The 10 mm from the hand-slide test is what
 * made the car report 26-31 cm. */
#ifndef WP_EDGE_OFFSET_MM
#define WP_EDGE_OFFSET_MM 68
#endif
/* 19 Nov: the spill past an edge comes from the beam cone, so it grows with
 * the distance to the face (spill = range x tan(half beam)). The probe now
 * scales it with the face range measured at EACH edge:
 *   spill = face range at that edge x WP_EDGE_SPILL_PERMILLE / 1000.
 * 340 = 68 mm at 200 mm (the 18 Nov calibration), so a run at 20 cm gives the
 * same width as before; a run at 17.5 or 22.5 cm (inside the approach window)
 * or one that crept no longer shifts the width by up to 1.7 cm per edge.
 * CALIBRATE: permille = (raw span - true width) x 1000 / (range0 + range1),
 * median of 5 runs; both ranges are in the [WIDTH] edge lines. */
/* 19 Nov field calibration, 16.2 cm box, two clean runs with the range-scaled
 * probe: raw 291 at ranges 220/190 -> 315; raw 290 at 208/192 -> 320. Was 340
 * (68 mm at 200 mm from the 18 Nov runs, which had since-fixed bugs); 340 read
 * both runs about 1 cm narrow (15.1 / 15.4 cm).
 * 19 Nov (later), after the motion_plan wheel-sync fix: 315-320 was fitted to
 * spans inflated by sideways slip during the turns. Three clean runs on the
 * 16.2 cm box (one with the box flipped) gave raw spans 193 / 206 / 202 at face
 * ranges ~195 mm each side -> permille 79 / 110 / 101, median ~100. The two
 * sides spill unevenly (side 1 about -37 mm, side 2 about +77 mm: the sonar
 * axis is skewed toward side 2, same with the box flipped), but the width only
 * uses their sum.
 * 19 Nov (photo run, ruler on the floor): with the car's true position read
 * from the photos, the echo held about 1-1.5 cm past each edge at ~20 cm, and
 * the "uneven sides" above were turn slip, not the sonar. The rest of the
 * ~4 cm the 100 absorbed was slip too. 60 = 1.2 cm at 20 cm.
 * 19 Nov (slow-turn run): 60 read 17.8 cm (raw 20.1 at 21/19 cm). The photo
 * estimate was wrong; the logged raw spans are what to fit. Five runs on the
 * 16.2 cm box: raw 20.1 / 20.7 / 20.6 / 18.4 / 20.1 at ~40 cm of face range
 * -> permille 98 / 113 / 110 / 55 / 98, median ~100. Back to 100.
 * 19 Nov (beam-shift firmware): five more runs, raw 20.6 / 21.6 / 20.1 / 22.2 /
 * 21.9 -> permille 105 / 136 / 97 / 155 / 127, widths all 0-2 cm high. Over
 * all ten runs the median is ~108: 110. The run-to-run scatter (+-1 cm) is
 * position drift during the side-steps, not this constant.
 * 19 Nov drift check (11.5 cm face, IR stops marked on the floor): the car
 * slid ~3.7 cm toward side 1 by the end of side 1 and ~5.1 cm by the end of
 * side 2, unseen. All values above were fitted to those drifted spans. With
 * the tape fix, the true lost-face points were ~8.2 / ~7.0 cm from the tape:
 * (152 - 115) / (220 + 199) -> ~88. PROVISIONAL 90: refit from the [WIDTH]
 * edge lines of tape-fixed runs (raw_mm there is already corrected). */
/* 19 Nov 11:45-12:17, four encoder-only runs (11.5 / 16.2 cm, centred): the
 * raw spans fell short of (box + 2 x 90-permille spill) by 1.2, 2.1, 1.2,
 * 2.1 cm, the same for both boxes and both odometry scales: a fixed ~0.8 cm
 * per edge. 50 removes it (~1.0 cm spill at 21 cm instead of 1.9). */
/* 20 Nov (new room, compass off): with 50, every run read wide: 16.2 cm box
 * -> 16.4 / 16.8 / 18.1, 10.5 cm -> 12.8 / ~11.9 / ~14.2, 20 cm -> 24.4 / 20.7.
 * Mean +1.9 cm (+-1.5 cm scatter), no clear trend with box size: ~0.95 cm more
 * spill per edge at ~20 cm -> 95. ROOM-SPECIFIC: the home floor fitted 50.
 * Use 50 again for the home floor. */
/* 21 Nov (tape fix off, nothing behind the box): one value for every edge.
 * Raw span minus true width, all logged runs: 16.2 cm box ~1.9-2.3 cm,
 * 10.5 cm box ~4.4 cm, 20 cm box ~4-6 cm. No single value fits every box;
 * 80 (~1.6-1.7 cm per edge at ~21 cm) splits 16.2 and 10.5: about -1.2 / +1.2. */
#ifndef WP_EDGE_SPILL_PERMILLE
#define WP_EDGE_SPILL_PERMILLE 80
#endif
/* Spill for an edge whose first off-face reading was "no echo at all"
 * (nothing behind the box within 4 m). The 95 above was fitted with a wall
 * ~67 cm behind the box; with no background the weak edge echo drops out
 * sooner, so less spill to take off. 21 Nov, 16.2 cm box, nothing behind,
 * re-search off: 95 read 12.9 / 14.9 / 14.2, 37 read 18.0 / 18.0, 66 read
 * 14.6 / 14.0. Fitted to all seven (raw span mean ~18.0 cm): 45.
 * 21 Nov 20:45: the same 16.2 cm box got 45 on one edge and 95 on the other
 * because a faint ~82 cm echo came and went, which is luck worth up to ~2 cm. Now the
 * same as WP_EDGE_SPILL_PERMILLE, so the switch does nothing. */
#ifndef WP_EDGE_SPILL_SILENT_PERMILLE
#define WP_EDGE_SPILL_SILENT_PERMILLE WP_EDGE_SPILL_PERMILLE
#endif
/* 19 Nov (07:20 run and every earlier clean run): with the 16.2 cm box
 * centred on the car, side 1 (first side searched, shown as L) loses the echo
 * ~3.6 cm BEFORE its edge and side 2 keeps it ~8 cm PAST its edge
 * (07:20: raw 4.5 / 16.1 cm; 05:29: 8.5 / 20.5 with a start ~2 cm off;
 * earlier: -37 / +77 mm spill, same with the box flipped). The width is right
 * because only the sum of the two edges counts, but the window the sonar hears
 * is centred about 5.8 cm toward side 2 (beam aimed off the car's axis, or
 * the sonar sitting off it). The probe moves both edges back by this much
 * (+ = toward side 2): edge side 1 += shift, edge side 2 -= shift. The width
 * does not change. A fixed length, not range-scaled: the probe always works
 * at 17.5-22.5 cm, and one range cannot tell an angle from an offset.
 * CALIBRATE with a box CENTRED on the car:
 *   shift = (raw_mm side 2 - raw_mm side 1) / 2   (the [WIDTH] edge lines,
 * dashboard "lost the face X cm out"), median of 5 runs.
 * 07:20: (161 - 45) / 2 = 58. 0 = no correction.
 * 19 Nov drift check: most of that 5.8 cm was the car sliding toward side 1
 * during the scan, not the beam. Measured from the tape the two lost-face
 * points were 2.9 cm past side 1's edge and still on 1 cm past side 2's:
 * no clear beam offset. 0 until tape-fixed runs say otherwise. */
/* 19 Nov, same four runs with the slide preset on: (lost side 2 - lost
 * side 1) / 2 = 2.6, 0.35, 1.5, 1.05 cm, side 2 long every time. Median 13. */
#ifndef WP_BEAM_SHIFT_MM
#define WP_BEAM_SHIFT_MM 13
#endif

/* ---- Tape re-reference -------------------------------------------------- */
/* The car starts on the black line. Whenever a sideways drive carries the IR
 * line sensors right across it, the probe resets its sideways position from
 * where the tape was seen, and corrects the edges found since the last fix. */
/* 19 Nov 11:22: the line-check wiggle never saw the tape although it runs
 * under the box, so the IR sensors are probably NOT 12.2 cm ahead of the
 * point the car spins about. Every tape fix uses that lever, so all fixes
 * are off until WP_IR_FORWARD_MM is re-measured: encoders only. */
#ifndef WP_USE_TAPE
#define WP_USE_TAPE 0
#endif
/* Relative tape fix (20 Nov). The car does NOT start centred on the tape:
 * the straight-drive crossings put the tape at -3.3 / -3.7 cm on one run and
 * the box centre at -3.05 (car started 3 cm off, box centred on the tape),
 * so resetting y to "tape = 0" (WP_USE_TAPE) would add that offset. Instead
 * the first straight sideways-drive crossing is a REFERENCE, and a later one
 * that sees the tape somewhere else measures the drift since then:
 *   13:58  -3.3 then -3.7  (drift -0.4)  width 20.1
 *   14:32  -0.5 then -3.5  (drift -3.0)  width 22.3, side 2 +2.5 long
 * Drives only (car facing sideways, IR 12.2 cm ahead in the travel
 * direction: the heading barely matters). A crossing that started dark uses
 * where the IR left the tape minus half the dark width seen (far edge).
 * Ignored with WP_USE_TAPE (absolute fixes). 0 = off. */
#ifndef WP_TAPE_RELATIVE
#define WP_TAPE_RELATIVE 0   /* 21 Nov: off at the user's request. With the IR lowered the tape reads ~56 mm dark,
                              * tape_half_mm never learns past 10 mm (crossings > WP_TAPE_MAX_SPAN_MM are rejected),
                              * so far-edge crossings came out ~18 mm off: false +2.0 / +1.6 cm fixes on the 10.5 box. */
#endif
#define WP_TAPE_HALF_MM 10       /* half the dark width a drive reads (18 mm tape + sensor spot); learned from full crossings */
#define WP_TAPE_REL_MIN_MM 5     /* drift under this: no correction */
#define WP_TAPE_REL_MAX_MM 45    /* drift over this: not the same tape / bad crossing, ignored */
#define WP_TAPE_REL_AGREE_MM 15  /* both sensors crossed: they must agree this well */
/* Wheel-axle centre to the IR line sensors, along the car. A wrong value
 * moves BOTH edges outward (or inward) by the error: the width changes by
 * twice it, the L/R balance does not. Measured 19 Nov: 12.2 cm. */
#ifndef WP_IR_FORWARD_MM
#define WP_IR_FORWARD_MM 122
#endif
/* Half the distance between the two IR line sensors (side by side across
 * the car, centred on it). Measured 19 Nov: 3 cm apart. The probe does not
 * need it (it averages the two sensors' crossings, which cancels the
 * spacing); the host-test car model uses it. */
#ifndef WP_IR_HALF_SPREAD_MM
#define WP_IR_HALF_SPREAD_MM 15
#endif
/* Which way the probe's first turn (side 1) goes, seen from behind the car:
 * 1 right, 0 left, -1 = ask the compass. 19 Nov: turns right first, but the
 * compass-learned sign labelled side 1 as L, so the dashboard had L and R
 * swapped. */
#ifndef WP_SIDE0_IS_RIGHT
#define WP_SIDE0_IS_RIGHT 1
#endif
/* 19 Nov 10:59 run: the 90 deg turn sweeps read the 1.8 cm tape as 3-7 cm
 * and their positions scattered +-3 cm, and on a small box no drive ever
 * crosses the tape (the IR is 12.2 cm ahead of the axle). So: go back to the
 * line before EVERY side-step, and there, facing the box, wiggle +-
 * WP_LINE_CHECK_CD to sweep the IR pair across the tape. At small angles the
 * geometry is simple, so the middle of each sensor's dark stretch gives the
 * real sideways offset. Each measured point is then one move away from a
 * checked position instead of a whole side's worth of slide. 0 = old way. */
#ifndef WP_RECENTRE
#define WP_RECENTRE 0
#endif
#define WP_RECENTRE_TOL_MM 15     /* closer than this to the line: check there, no return move */
/* Re-anchor once between the sides (20 Nov, 20.1 cm box with the start
 * photographed): side 1 (measured first) was within 0.5 cm, side 2 read
 * +3.2 cm. The sideways position had drifted by then; on the crossing the IR
 * saw the tape at logged -3.5 cm instead of 0. So after side 1's edge the
 * car goes back to the line, does the line-check wiggle facing the box, and
 * resets its sideways position before side 2. Side 1 is kept exactly as
 * measured (no share of the correction). Wiggle sees no tape or the
 * correction is too big: logged, and side 2 runs as before. +15-20 s.
 * Independent of WP_RECENTRE (every step) and WP_USE_TAPE (drive
 * crossings). 0 = off.
 * 20 Nov field runs: OFF. The squaring turns + wiggle moved the car several
 * cm on their own (10.5 cm box +4.6 with no fix applied), the wiggle's fix
 * was wrong once (16.2 cm box read 11.6) and it often saw no tape. */
#ifndef WP_REANCHOR
#define WP_REANCHOR 0
#endif
/* Re-anchor wiggle half-angle: IR (122 mm ahead) swings +-7.8 cm, so both
 * sensors (3 cm apart) cross the 1.8 cm tape for drifts up to ~5 cm. */
#define WP_REANCHOR_CHECK_CD 4000
/* Before the wiggle, square up: search the face's echo arc again on the
 * start spot (WP_REACQ steps) and turn so its middle sits where the start
 * search found it. The wiggle needs the heading: 1 deg off moves its answer
 * ~2 mm. Either search missing an end: no turn. +~20 s. 0 = off. */
#ifndef WP_REANCHOR_SQUARE
#define WP_REANCHOR_SQUARE 1
#endif
/* Tape home (24 Nov). Two runs on a 13 cm box read 25.0 / 21.2 cm: side 1
 * was right (edge ~4 cm), side 2 kept "seeing" the face to 20-24 cm, and
 * back at "0" the sonar read 146-149 cm (past the box), so the car was not
 * where the encoders said and the bypass then saw nothing ahead.
 * Now, before side 1, before side 2 and at the end, the car turns sideways
 * and drives its IR pair straight across the tape (WP_IR_FORWARD_MM ahead
 * of the axle, so facing sideways both sensors cross at the same point and
 * the heading barely matters). The middle of the dark stretch is the tape
 * centre: the sideways estimate is re-zeroed there, the car drives its axle
 * onto the tape, turns back to the box and reads the face. Each side is then
 * measured from the tape, so drift on one side cannot reach the other, and
 * the car ends on the line for the bypass.
 * The sweep before each side always faces WP_HOME_FACE: an error in
 * WP_IR_FORWARD_MM then shifts both sides' origin the same way and cancels
 * in the width (opposite facings would add 2 x the error). The end home
 * picks whichever facing needs less reversing.
 * A sweep that sees no tape: logged, the probe carries on without it (and
 * stops trying if neither sensor read dark at all). 0 = off (old way). */
#ifndef WP_TAPE_HOME
#define WP_TAPE_HOME 1
#endif
#define WP_HOME_FACE (-1)          /* facing during the side homes: -1 toward side 2, +1 toward side 1 */
/* The IR sweeps from this far before the expected tape to this far past
 * it: tape position uncertainty (~7 cm seen on 24 Nov) + half the ~5.6 cm
 * dark stretch the lowered IR reads. */
#define WP_HOME_WINDOW_MM 100
#define WP_HOME_SWEEP_DCMS 40      /* sweep speed: slow, so the IR edges are sharp */
#define WP_HOME_DARK_MIN_MM 8      /* one sensor's dark stretch accepted as the tape (drive) */
#define WP_HOME_DARK_MAX_MM 100    /* lowered IR reads the 18 mm tape as ~56 mm */
#define WP_HOME_AGREE_MM 25        /* both sensors crossed: their tape centres must agree this well */
#define WP_HOME_MAX_FIX_MM 120     /* tape further than this from the estimate: not the line, not used */
#define WP_HOME_MAX_REVERSE_MM 260 /* longest blind reverse a home may need (true mm; ~222 from the line) */
/* Share of a home's fix given back to the side just measured (1 all, 2 half,
 * 0 none: plain re-zero). The fix is mostly slide built up over that side's
 * moves (24 Nov: side 1 read 4.4 cm short, side 2 14.4 long, and the drift
 * came back on side 2), so each bracket point gets its per-move share. Half:
 * all overcorrects in the sim (part of the fix is the home's own turns), and
 * half keeps a one-off jump at the switch within ~1.5 cm. */
/* 24 Nov 14:30 field run (half): the end home pulled side 2 in by 2.6 cm
 * (13.0 -> 10.4) and side 1 stayed short at 5.3: both under-corrected, so
 * all of it (1). The sim over-corrects with 1; the car is believed here. */
#ifndef WP_HOME_RETRO_DIV
#define WP_HOME_RETRO_DIV 1
#endif
/* Only for steps out to here. Further out the drive back crosses the tape
 * anyway (IR 12.2 cm ahead of the axle) and returning every step costs too
 * much time on a wide box. */
#define WP_RECENTRE_MAX_MM 120
#define WP_LINE_CHECK_CD 2500     /* wiggle half-angle: IR sweeps +-5.2 cm (both sensors cross within ~3.6 cm) */
#define WP_LINE_DARK_MIN_MM 5     /* one sensor's dark stretch in the wiggle, as lateral mm */
#define WP_LINE_DARK_MAX_MM 80    /* the IR reads the 18 mm tape as up to ~7 cm in turns */
/* Slide assumed per move before any tape fix (0.1 mm, + = toward side 1,
 * the first side searched). 19 Nov drift check: the car slid ~0.5-0.7 cm
 * per move toward side 1, unseen by the encoders; the 10:40 run (edges
 * 2.5 / 13.6 cm raw on a centred box) fits the same. CALIBRATE with a
 * centred box: if side 1 still reads short and side 2 long, raise it; the
 * other way round, lower it. Each 10 (1 mm/move) moves the L/R balance by
 * roughly the number of moves between the two edges (~6) mm. */
#ifndef WP_SLIDE_START_DMM
#define WP_SLIDE_START_DMM 60
#endif
/* Predict the slide on each move from what the tape fixes learned. */
#ifndef WP_SLIDE_LEARN
#define WP_SLIDE_LEARN 1
#endif
/* Largest learned slide per move (0.1 mm). 19 Nov field: ~5-7 mm; 24 Nov
 * tape homes: ~20 mm (7-8 cm over 5-6 moves). */
#define WP_SLIDE_MAX_DMM 300
/* Turns starting or ending this close to the line (estimate) are not used. */
#define WP_TAPE_NEAR_MM 30
/* Dark stretch accepted as the tape (true mm, both sensors together); the
 * tape is ~18 mm wide. Anything else (barcode, shadow) is ignored. */
#define WP_TAPE_MIN_SPAN_MM 12
#define WP_TAPE_MAX_SPAN_MM 30   /* 19 Nov 10:27 run: a ruler and marker tapes near the
                                    line read 38-65 mm dark and gave +-3 cm fake fixes */
/* A fix may correct at most this plus WP_TAPE_FIX_PER_MOVE_MM per move since
 * the last one (field slide ~5-7 mm per move). Bigger: not the line. */
#define WP_TAPE_FIX_BASE_MM 20
#define WP_TAPE_FIX_PER_MOVE_MM 15
/* After the return to the middle, still more than this off the line (by the
 * tape fix): go the rest of the way, at most WP_RETURN_EXTRA_MOVES times. */
#define WP_RETURN_TOL_MM 15
#define WP_RETURN_EXTRA_MOVES 2U
/* A raw span under the two spills + this means the face was lost on both sides
 * almost at once (car not facing the box): fail instead of reporting ~0 cm. */
#define WP_MIN_SPAN_MARGIN_MM 30

/* ---- Approach ---------------------------------------------------------- */
/* The car first drives straight to this sonar-to-face distance. 20 cm: close
 * enough that the echo drops off sharply past an edge (the corner echo grows
 * faster with offset at short range), far enough that the 170 mm swing circle
 * of an on-the-spot turn clears the face with about 10 cm to spare. */
#define WP_TARGET_RANGE_MM 200
#define WP_TARGET_TOL_MM 25       /* within this of the target: start probing */
#define WP_START_MAX_MM 800       /* GP20 with something this near ahead: approach and probe */
#define WP_APPROACH_STEPS 6U      /* approach drives (each at most 3/4 of the remaining gap) */
#define WP_APPROACH_STOP_MM 160   /* live range below this while approaching: stop now */
/* Self-calibrating odometry: if the approach covered at least this much
 * (sonar range before minus after), the probe uses sonar travel / encoder
 * travel as its odometry scale instead of WP_ODOM_PERMILLE. Start the car
 * 50-80 cm from the box to get this. Accepted only inside the bounds. */
/* 19 Nov 11:45 / 11:50 runs: the approach learned 777, and both widths came
 * out ~10 % narrow (11.5 -> 10.3 cm, 16.2 -> 14.0 cm); 860 x the same raw
 * spans gives 11.8 / 15.9 cm. The approach sonar travel under-reads, so the
 * self-calibration is off and the bench 860 is used. 1 = learn it again. */
#ifndef WP_ODOM_SELF
#define WP_ODOM_SELF 0
#endif
#define WP_ODOM_SELF_MIN_MM 200
#define WP_ODOM_SELF_MIN_PERMILLE 700
#define WP_ODOM_SELF_MAX_PERMILLE 1050

/* ---- Search ------------------------------------------------------------ */
#define WP_COARSE_STEP_MM 40      /* step outwards until the face echo is lost */
/* Sim 19 Nov: 20 lost ~1.5 cm of width for little L/R gain; keep 10. */
#ifndef WP_RESOLUTION_MM
#define WP_RESOLUTION_MM 10
#endif
/* stop halving when the edge bracket is this small */
#define WP_MAX_LATERAL_MM 320     /* give up if no edge within this offset (box > 60 cm);
                                   * the side WP_BEAM_SHIFT_MM points to gets 2 x shift more,
                                   * so both sides reach the same true edge offset */
#define WP_OFF_RISE_MM 25         /* reading this much beyond the expected face = off the face */
#define WP_NEARER_MM 50           /* a reading this much nearer than the face is not the face */
#define WP_REF_FOLLOW_MM 20       /* face reference follows changes up to this (turn drift, 1-2 cm per step), no more */
#define WP_MIN_FACE_MM 110        /* face nearer than this: too close to turn safely */
#define WP_PATH_MARGIN_MM 150     /* sideways drive needs this much room beyond the step */
#define WP_PATH_CHECK_MIN_MM 30   /* steps shorter than this skip the sideways range check */
#define WP_SAMPLES 5U             /* forward samples per measurement (median) */
#define WP_PATH_SAMPLES 3U        /* samples for the sideways room check */
#define WP_MAX_MOVES 48U          /* side-steps per probe (returns to the line count) */

/* ---- Turns and motion -------------------------------------------------- */
/* 19 Nov photo run: single side-steps landed 2-3 cm off where the encoders
 * said, at random (one run ended 9 cm off, the next back home): wheel slip
 * in the 6 cm/s turns on the wooden floor. 4 cm/s (the line-test speed;
 * below the 5 cm/s stall-detect target) and a full stop before every turn. */
#define WP_TURN_DCMS 40
#define WP_PRE_TURN_MS 300U       /* stand still this long before a turn starts */
#define WP_DRIVE_DCMS 60
/* Turn self-calibration: once the coarse side-steps that stayed on the face
 * add up to WP_TURN_CAL_MM, their total range change corrects the 90 deg turn
 * command by half (the sonar's 1 cm rounding telescopes over the sum). */
#define WP_TURN_CAL_MM 100
/* Turn check at the start: out 4 cm and back to the middle, repeated (max
 * WP_CAL_ROUNDS) until the range at the middle changes by no more than
 * WP_CAL_OK_MM. 18 Nov: the car turned ~73 deg for "90", one round only got
 * part of it and the car crept from 20 to 11 cm during the search. */
/* 19 Nov: 1 round (was 3). The car stays square after the wheel-sync fix and
 * every extra round is two more turns that can slip. */
#define WP_CAL_ROUNDS 1U
/* Creep guard: a face reading this much nearer than the start range makes
 * the car back straight away to the start range (sideways position kept). */
#define WP_BACKOFF_TRIGGER_MM 25
#define WP_BACKOFF_MAX_MM 120
/* A finite 'off' reading at most this far beyond the face, taken while the
 * car has crept off the start range, may be creep, not an edge: restore the
 * range once and measure the same spot again (real edges read 90+ cm). */
#define WP_CREEP_RISE_MM 80
#define WP_CAL_OK_MM 10
#define WP_TURN_CAL_MIN_STEP_MM 35  /* shorter moves are too short to judge */
#define WP_TURN_CAL_MAX_CD 1500     /* largest correction at once (15 deg) */
#define WP_TURN_90_MIN_DDEG 550
#define WP_TURN_90_MAX_DDEG 1150
/* Compass use. The LSM303 sits next to the motors: on the 18 Nov field run
 * its 90 deg readings made the car turn past 90 deg and come back crooked
 * (width 1 cm). Now it is used ONLY to square back up to the box after each
 * side-step (it reads the same value every time the car points the same
 * way); the 90 deg turns themselves are encoder turns, equal out and back,
 * calibrated by the sonar. 0 = never use the compass. */
/* 20 Nov (new room): OFF. The compass is bent by the room, so its squaring
 * left the car 5-15 deg crooked at the ping. The face still echoed (it does
 * out to ~±18 deg), but the sonar, 78 mm ahead of the axle, sat 1-2 cm to the
 * side: 18.9 and 13.6 cm for the 16.2 cm box with it, 16.4 and 16.8 without.
 * Cost (sim): turns uneven by ~4 deg per step drift until the face is lost,
 * and the probe stops with reason 7 instead of measuring. 1 = squaring back. */
#ifndef WP_USE_COMPASS
#define WP_USE_COMPASS 0
#endif
#define WP_TURN_TOLERANCE_CD 300  /* off home heading by more than this after the turn back: nudge */
#define WP_COMPASS_DISTRUST_CD 3000 /* more than this off home after a turn back: ignore the compass */
#define WP_TURN_FIXES 2U          /* correction turns per turn */
/* Re-find the face (20 Nov, new room): the compass squared the car to the
 * wrong heading after the side-steps. Its log said within +-4 deg, yet the
 * sonar heard no echo at all (400 cm), even 1 mm from where it had just read
 * the face at 20 cm, and past one edge it missed the wall that the other
 * side saw at 65-70 cm. A flat face tilted more than a few degrees sends the
 * ping away, so the spot looked "past the edge" and the width came out 6 cm
 * for a 16.2 cm box.
 * Now a turn back that hears NO echo (400) turns on the spot in
 * WP_REACQ_STEP_CD steps, first one way then the other, up to
 * WP_REACQ_STEPS steps each way, and reads the sonar at each angle. The face
 * counts as found only if it echoes at two angles at least WP_REACQ_SPAN_CD
 * apart: a box corner just past the edge echoes over a narrow arc only (~6 deg
 * at 20 cm), a flat face over a wide one. Found: the car turns to the middle
 * of that arc, takes it as square, measures again and stops using the
 * compass. Not found: back to the heading it had, and the spot is off the
 * face as before. On a spot known to be on the face (turn check at the start)
 * one angle is enough.
 * Only "no echo" readings start a search: square and past an edge the sonar
 * hears the background (home: wall at 240-255 cm, 20 Nov room: 65-70 cm). With
 * nothing within 4 m behind the box every edge costs one search (~12 s).
 * CHECK on the car: the search should only appear when the heading is off. */
#ifndef WP_REACQ
#define WP_REACQ 0   /* 21 Nov: off at the user's request (the no-echo re-search hurt the width) */
#endif
#define WP_REACQ_STEP_CD 400      /* 4 deg per step */
/* 20 Nov field: the face echoed from -16..-20 to +16 deg. Up to 32 deg each
 * way leaves room for the ~22 deg a re-find then needs, plus a closing miss. */
#define WP_REACQ_STEPS 8U         /* up to 32 deg each way */
#define WP_REACQ_SPAN_CD 800      /* never accept an arc narrower than this (a corner echoes over ~6 deg) */
#define WP_REACQ_MAX 10U          /* searches per probe (time) */
/* 1 = search after every off-face reading, also ones that hear something
 * (slower: every edge costs a search). */
#ifndef WP_REACQ_ALL_OFF
#define WP_REACQ_ALL_OFF 0
#endif
#define WP_COMPASS_MIN_CD 1500    /* first 90 deg turn must move the compass this much (sign only) */

/* ---- Timing ------------------------------------------------------------ */
#define WP_SETTLE_MS 350U         /* after stopping: let the 3-ping rolling median refill */
#define WP_RANGE_WAIT_MS 2500U    /* no fresh range for this long: abort */
#define WP_TIME_LIMIT_MS 600000U  /* whole probe (18 Nov: ~3 min; returning to the line each step ~1.7x that) */
#endif
