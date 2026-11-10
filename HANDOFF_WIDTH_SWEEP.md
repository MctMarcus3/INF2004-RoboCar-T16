# Handoff: Buddy 5 object-width estimation (11 Nov 2026)

Continue from here on any machine. Full design notes: [docs/WIDTH_SIDEWAYS_SWEEP.md](docs/WIDTH_SIDEWAYS_SWEEP.md).

## Where things stand

- **Goal:** accurate width of a flat box (test box 11.8 cm) with the HC-SR04.
- **Status:** a wheel-assisted *sideways sweep* replaces the head-only scan in the
  **bench image** (`firmware/robocar_mqtt_bench.uf2`). Motion, safety and return
  now work on the robot. Width is **not reliable yet** (see results below).
- **Latest firmware:** bench UF2 SHA-256 `220bc7c98cad7952f10cfe734479167b61e312dde30e35ab6a22a9274a5adf12`
  (the *fitted-reference rule* plus the sweep's own odometry calibration, below).
  **Built and host-tested, not yet run on the robot.**
- **Next action:** flash it, run **Scan while stopped 5 times** with the box at
  22 cm, record with `tools/sweep_record.py`, analyse, then decide (see *Next steps*).

## Git state (important)

- Branch `bettina` is the verified commit `030f663` (from `fix/verified-motor-firmware`)
  **plus all of today's work, uncommitted unless this file is in a commit**.
- `origin/bettina` on GitHub still holds an older, different commit `91f98ac`
  ("Update Buddy 5 body-turn scanning"). Local `bettina` has diverged from it, so a
  plain `git push` to `bettina` is rejected; pushing there would need a force push
  that replaces `91f98ac` on GitHub. A local backup branch
  `backup/bettina-before-motor-merge-20261111` points at `91f98ac` (Windows PC only).
- Untracked leftovers on the Windows PC, not needed: `build_make/tools/elf2uf2.linux-stale`
  (a stale Linux build of the UF2 packer, renamed so the Windows build works) and
  about 60 old `firmware/robocar_body_width_*.uf2` etc. files (git-ignored). They make
  plain `python tools/check_release.py` stop with "Unverified extra UF2"; move them
  out of `firmware/` if you want that check to pass unmodified.

## Why the head-only scan could not work (settled)

- A flat face reflects like a mirror: the HC-SR04 hears it at the perpendicular
  distance while the beam (about +/-20 deg) still covers the point straight in front.
  Head travel is only about 19 deg right / 28 deg left (servo command 30 / 150), so
  the drop-out angle measured the **beam**, not the box. Proof: moving the box 5 cm
  sideways did not move the left drop-out (140-145 commanded deg at 20 and 30 cm).
- **Hand-slide test** (box slid sideways in front of a stationary sensor at 30 cm):
  the reading starts to rise within 0.1-0.6 cm of the true edge and jumps to the
  wall about 2-2.6 cm past it. Width from the rise points: 12.5 cm vs 11.8 true.

## What the sideways sweep does (bench image only)

Scan while stopped, robot disarmed and stopped, forward echo 15-45 cm:
1. Right edge: body turns 30 deg left, head command 30 (about 19 deg right), reverse at
   6 cm/s pinging every 60 ms; wheel odometry tracks the sonar's sideways position.
   Stop at the edge, drive back (5 mm short), turn square.
2. Left edge: mirror image (body 30 deg right, head command 150).
3. Width = right edge - left edge - echo tails (1.2 % of range each), published as
   `apparent_width_cm`; raw edge offsets go out in `right/left_clearance_cm` as
   `offset_mm + 201` (0 = not found). The dashboard shows them signed.

Safety: GP21, STOP, Wi-Fi/broker loss, encoder/servo faults, stall/blocked move,
or 45 s cap stop the wheels and abort. Moves only away from the box, retraces
5 mm short. Manual-driving PWM caps. Auto scan disabled in this image. The
mission (`robocar_full_system.uf2`) and line-test images contain no sweep code
(`ROBOT_WIDTH_SWEEP` = `ROBOT_MQTT_MANUAL_TEST`); their behaviour is unchanged.

Key constants: `app_program/width_sweep.h`. Code: `app_program/width_sweep.c`, hooks
in `task_perception.c`, `task_motion.c`, `robot_navigation.c`, `robot_diagnostics.c`
(quiet routine logs during a sweep), fields in `robot_state.h`.

## Bugs found on the robot today, all fixed

| Symptom | Cause | Fix |
|---|---|---|
| No width, 38 s timeout | Planner "left" turn physically turns this car **right**; body faced same way as head | `SWEEP_CHASSIS_TURN_SIGN = -1` (if wiring changes so positive turns go left, set 1) |
| Right edge never found | Background only 12-15 cm behind the box; fixed 15 cm jump test | Edge test vs odometry-predicted face level |
| Sweeps scattered, "not found" shown | Edge zone flickers face/background; negative offsets clamped | Edge confirmation rule; signed offsets |
| Robot crept back 2.5 cm/run | Return leg 15 mm short | 5 mm short |
| Left edge found after 1-5 cm | 40 deg body turn left the sonar near the beam limit | Left pass turn 30 deg |
| Left edge at about +180 mm in 3/5 runs | Rule followed a gradual corner echo up to the wall jump | Median face-level rule |
| Median rule: 26-28 cm every run | Encoders over-read 16 % (300 mm push read +349/+347) and real track is 115 mm, not 145, so the face level fell, the rule kept resetting and waited for the wall | Sweep-only odometry calibration + **fitted face reference** (current, untested) |
| False edge from stray echoes | Edge placed at an earlier stray, not the triggering pair | Edge at the first ping of the triggering evidence |
| Sweep aborted mid-return | Encoder feedback invalid for a split second | Tolerate encoder glitches under 300 ms (motion task still stops the wheels meanwhile) |

## Bench results so far (11.8 cm box)

| Firmware | Runs | Widths (cm) | Notes |
|---|---|---|---|
| 2-of-4 rule, 40 deg left | 5 at 22-28 cm | 13, 12, 10, 9, 3 | false early left edges; robot crept back |
| 3-of-5 rule, 40 deg left | several | 14, 5, ... | left pass lost the face early |
| 3-of-5 rule, 30 deg both | 5 at 22 cm | 25, 23, 24, 10, 11 | returned to spot every time; L edge bimodal (+58 / +180 mm) |
| Median rule (`798e00bc`) | 6 at 22 cm | 26, 27, 28, 27, ... | consistent but always at the wall jump (odometry error) |
| Fitted reference + odometry (`8bb54cee`) | 2 at 22 cm | 21, aborted | edges symmetric for the first time (R +112 / L +104) but about 5 cm too far out each; 2nd run aborted on a split-second encoder glitch |
| **+ encoder-glitch grace + per-ping decision log** (`220bc7c9`) | 0 | - | **to test next**; `tools/sweep_analyse.py` now shows the firmware's own decision per ping |

Recordings: `validation/width-sweep-bench/*.jsonl` (sets c-g above; f includes
the 300 mm hand-push encoder test at 03:59; g the 21 cm run and the encoder-glitch abort). The right
edge has been the steadier one (+77..+122 mm). In nearly every pass the corner echo
shows as a 3-13 cm step or rise before the wall jump; that onset is the real edge.

## Fitted-reference rule (current firmware)

The face reading changes linearly with the sonar's forward position while backing
away. Reference = least-squares line through the last 8 face pings (slope clamped
-1.6..-0.4). Ping is face if `-40 <= reading - line <= +10 mm`; past-edge if `>= +30 mm`
or a clean no-return; ambiguous otherwise (counts as not-past). A clearly nearer
reading resets the reference. Edge = 2 past-edge in a row or 3 of the last 5, after
6 face pings, at the first ping of that evidence. Odometry for the sweep only:
`SWEEP_ODOMETRY_PERMILLE 860` (true mm per encoder mm) and `SWEEP_TRACK_MM 115`; turns
and returns still use the planner's encoder units, so the robot retraces exactly.
The shared `ROBOT_ENCODER_*_COUNTS_PER_METRE` (9397/10300) and `ROBOT_TRACK_WIDTH_MM`
(145) are unchanged; tell the motion owner they look about 16 % low / 30 mm wide.
Simulated with the measured encoder/track errors: corner step, gradual rise, strays
1-in-4, flicker, near background, faults; all 8-20 cm faces within 8 mm.
Repeat the hand-push test (push 300 mm, read Left/Right travel) to confirm 0.86.

## Next steps

1. Flash `firmware/robocar_mqtt_bench.uf2` (`220bc7c9...`). **Restart the dashboard**
   (an old window shows raw `R 312 mm` instead of signed `R +111 mm`).
2. Box 11.8 cm, flat face square and centred **22 cm** from the sonar, sides clear for
   about 50 cm, wall behind is fine. Robot disarmed, Auto scan off, hand near GP21.
3. Start the recorder, then **Scan while stopped x5** without touching anything:
   `telemetry_gui/.venv/bin/python tools/sweep_record.py --broker <broker-ip> --out validation/width-sweep-bench/2026-11-12-median.jsonl --seconds 900`
4. `telemetry_gui/.venv/bin/python tools/sweep_analyse.py validation/width-sweep-bench/2026-11-12-median.jsonl`
5. Decide:
   - R and L edges each steady within about 1-2 cm and roughly equal: refit
     `SWEEP_TAIL_PERMILLE` from the mean error (formula in the design doc), rebuild,
     then validate with a second box width.
   - Still scattered: either **calibrate to the known box** at a fixed distance (only
     valid if the assessment object/placement is fixed), or redesign to measure both
     edges in **one straight pass** (no turns between edges) to remove inter-pass error.
   Realistic HC-SR04 expectation with this method: about +/-2-3 cm.

## MacBook setup (Apple Silicon)

```bash
git clone https://github.com/MctMarcus3/INF2004-RoboCar-T16.git && cd INF2004-RoboCar-T16
git checkout <branch with this work>   # see "Git state"
bash tools/prepare_width_build.sh      # Arm GNU 15.2.Rel1 + Pico SDK 2.3.1 into the checkout
```

Dashboard: create `telemetry_gui/.venv` (Python 3.12) and install
`telemetry_gui/requirements.txt`; see SETUP.md. Saved Wi-Fi/broker passwords from
Windows do not transfer; re-enter them. Broker on the Windows PC was `192.168.10.201:1883`;
use whichever laptop now runs Mosquitto (`ipconfig getifaddr en0` on the Mac).

Host tests:

```bash
make -C tests -B all syntax PICO_SDK_PATH="$PWD/sdk/pico-sdk"
telemetry_gui/.venv/bin/python tools/run_host_tests.py        # expect 62/62 PASS
(cd telemetry_gui && .venv/bin/python -m unittest discover -p "test_*.py")
```

Bench firmware build + publish (same flags as `tools/build_full_system.ps1 -ManualTest -Publish`):

```bash
export PATH="$PWD/.toolchains/arm-gnu-toolchain-15.2.rel1-darwin-arm64-arm-none-eabi/bin:$PATH"
mkdir -p build_make/mtkernel_3/lib/libtm/sysdepend/pico_rp2040/usb
make -C build_make -j8 SMP=1 CONSOLE=usb_cdc WIFI=cyw43 WIFI_JOIN=1 WIFI_NETIF=1 \
  WIFI_DHCP=1 WIFI_DNS=1 WIFI_UDP=0 WIFI_TCP=0 BUDDY1=1 MQTT_MANUAL_TEST=1 \
  LINE_FOLLOW_TEST=0 EXE_FILE=robocar_mqtt_bench PICO_SDK_PATH="$PWD/sdk/pico-sdk" \
  HOST_DEVELOPER_DIR="$(xcode-select -p)"
telemetry_gui/.venv/bin/python tools/publish_firmware.py --manual-test
```

Mission image: same with `MQTT_MANUAL_TEST=0 EXE_FILE=robocar_full_system` then
`publish_firmware.py`; line test: `LINE_FOLLOW_TEST=1 EXE_FILE=robocar_line_follow_test`
then `publish_firmware.py --line-follow-test`. Rebuild all three after editing shared
files, then `python tools/check_release.py`. The Mac toolchain is a different build of
the same compiler version, so UF2 hashes may differ from the Windows ones above.

## Things that tripped us up

- Flash the **repo** UF2, not an older copy in Downloads.
- Two MQTT clients with the same client id disconnect each other (the recorder now
  uses a unique id).
- The robot's diagnostic queue still drops some pings near the edges even with routine
  logs paused; the firmware itself sees every ping. Offline replays are approximate.
- Running the host tests rewrites `validation/host-tests.json` and two
  `validation/*-synthetic.png` plots.
- The chassis turn direction and head angles (30 -> about 19 deg right, 150 -> about 28 deg
  left, from photos) are bench measurements; recheck if the servo or motors are rewired.
