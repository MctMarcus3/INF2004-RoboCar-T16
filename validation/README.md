# Software verification evidence, 27 October 2026

## 3 November 2026 branch repair (current)

Branch `fix/verified-motor-firmware` preserves the 2 November physical wheel
swap: left M2/GP10–11 with encoder GP0–1 (9397 counts/metre), right M1/GP8–9
with encoder GP26–27 (10300 counts/metre). These constants are retained team
calibration values, not new physical measurements.

- `host-tests.json`: **39 native programs, 7 Python programs**, including
  **127 GUI cases** and 8 release-handoff regressions, pass. Native compilation
  and syntax checks use `-Wall -Wextra -Wpedantic -Werror`.
- **40 isolated broker/GUI checks pass:** 13 general, 8 manual, 10 diagnostic
  and 9 feature checks. Synthetic fixtures use ephemeral loopback brokers,
  exercise real button events and binary acknowledgements, and never publish to
  the physical robot's topics or its broker.
- `test_motor_output` executes the real driver with modeled registers: zero
  output before GPIO mux selection, explicit PWM divide-by-one, both corrected
  channels, 58,081 signed/clamped requests, atomic command readback and STOP.
  An unexpected write to the servo or another peripheral fails the model.
- `test_release.py` rejects a changed source, stale/missing v2 alias, unverified
  extra UF2 and a changed post-verification image. A failed ELF verification
  cannot replace the canonical image.
- Both profiles are rebuilt and inspected against their actual ARM ELF and
  source hashes. `motor_init`, `motor_set_speed` and `motor_stop` must be linked.
  `uf2_aliases` lists the byte-identical compatibility name for each profile.
  `python tools/check_release.py` verifies all four release filenames.
  The manifests identify source commit `8cb25b0`, with no local application
  changes. The subsequent evidence/image commit only records prepared outputs
  and this verification note; it does not change the compiled application.
- `-Publish` on the build helper runs `tools/publish_firmware.py`; plain build
  outputs remain under `build_make`. Publication never discovers or writes a
  Pico drive. Static main RAM remains 67,060 bytes assessment / 67,076 bench;
  telemetry remains 1022 meaningful bits / 128 bytes.

The matching GUI is in this checkout. The local ignored environment may reuse
an existing Python installation; credentials/profiles remain outside Git.
Historical dated batches below describe their own source/images. Current
checksums and build scope come from the two manifests, not older inline hashes.
No robot was flashed, actuated or physically retested in this repair. The first
manual flash must be followed by raised-wheel direction, encoder-polarity,
release/timeout/connection-loss and GP21 STOP checks before floor operation.

The integrated firmware was built and inspected, **not flashed**. No integrated
hardware result is claimed. Start with [the setup guide](../docs/INTEGRATED_SYSTEM.md)
and [requirement status](../docs/REQUIREMENT_TRACEABILITY.md).

`repository-layout.json` records a clean staged-tree export check: source/image
checks and the host suite pass without an external sibling GUI folder. See
[SETUP.md](../SETUP.md) for installing dependencies on a fresh clone.

- `firmware_manifest.json`: exact UF2/ELF SHA256, matching flash bytes, RP2040
  family/blocks, all-subsystem linked symbols, SRAM flash-save routines, reserved
  settings sectors, source hashes and actual ELF static RAM/flash size.
- `host-tests.json`: 34 passing native programs (33 tests plus a layout reporter)
  and six passing Python programs, including the 51-test desktop unit suite.
  Strict native compile/syntax checks used C11, `-Wall -Wextra -Wpedantic -Werror`.
  GPIO/kernel/network models are explicitly identified in test output.
- `representation.json`, `.csv`, `_fields.csv`, `_wire_fields.csv`, and the two
  ARM `.s` probes: measured Cortex-M0+ layout for 40 records / 385 members,
  controlled scalar reference comparisons and complete full-wire bit offsets.
  These are per-record comparisons, not historical whole-firmware RAM savings.
- [Desktop integration record](../telemetry_gui/integration-results.json):
  13 passed PC-only checks with real anonymous/authenticated Mosquitto brokers,
  binary simulator and native Qt GUI. This does not exercise Pico radio or USB.
- `manual-firmware-manifest.json`: separate opt-in bench image, with a linked
  manual command handler; the assessment manifest proves that handler absent.
- [Manual GUI/broker checks](../telemetry_gui/manual-integration-results.json):
  six additional checks with an isolated loopback broker and PC fixture.
  No commands were sent to the real robot.

Host tests include encoder wrap/remainders, PID, framed barcode capture/overflow,
known synthetic hump geometry and freshness, scan geometry/unsafe-gap rejection,
navigation stop/bypass/reacquisition, coherent concurrent state/IRQ rings,
USB/profile bounds, mocked actual lwIP adapter recovery, torn configuration
records and C/Python protocol interoperability. The sonar test simulates MMIO and
pauses the real ISR before committing an echo across revoke/re-enable; obsolete
results cannot refresh measurements. These models do not reproduce all physical
interrupt ordering or scheduler timing.

The current full telemetry has1022 meaningful bits /128 bytes; heartbeat has
84 bits / 11 bytes. Diagnostic command lengths are one or two bytes. All
65,536 two-byte command words, all allowed telemetry periods and 1,000 randomized
full-frame round trips were checked. A same-field compact JSON reference is
2,048 bytes. Transport/topic overhead is excluded from this comparison.

Current static main RAM is67,060 bytes for assessment and67,076 for the bench
image. The manifests record exact flash sizes and hashes. Remaining main RAM is
not measured free heap: dynamic kernel allocations,
task stacks and runtime peaks must still be measured. Physical ECHO voltage,
USB save/reboot, Wi-Fi recovery time, control/scan deadlines, calibration,
accuracy and complete autonomous operation remain unverified. Apparent acoustic
width is explicitly uncalibrated and physical width validity remains false.

Reproduce using `tools/test_full_system.ps1`, `tools/build_full_system.ps1`,
`tools/verify_firmware.py`, `tools/measure_representation.py` and the desktop
folder's `integration_test.py`. `tools/package_release.py` creates a public
source/GUI/UF2 bundle without local credentials or virtual environments.


28 October sensor/debug update:

- `diagnostics-gui-integration.json`:10 additional isolated Mosquitto/Qt checks,
  including actual C encoder output, every subsystem, filter/pause/export and
  proof that diagnostic-only traffic cannot refresh robot liveness.
- `diagnostic-overhead.json`: measured static RAM change from commit3540055
  (1592 bytes), with its scope/limits;32x48-byte packet storage separately.
- `diagnostic_wire_fields.csv`: all twelve minimum-bit record schemas and
  header/payload offsets. Native tests exercise90000 concurrent producer attempts;
  Python tests cover1800 diagnostic round trips plus actual C vectors and complete
  descriptor agreement. The39-record/351-member ABI inventory includes logger
  state. The51 GUI units include top-down geometry, log bounds, source IMU age
  handling and fresh same-boot STOP acknowledgements.
- GUI previews are explicitly SYNTHETIC. The new debug dashboard preview is in
  telemetry_gui/debug-dashboard-preview.png. Physical width/IMU/motor accuracy
  is not inferred from screenshots or passing software tests.

28 October dashboard refresh and confirmed-sonar update (previous batch):

- `host-tests.json`: all 34 native programs and 6 Python programs pass, including
  **64 GUI unit cases**, 2,000 randomized edge-estimation fixtures, packed-range
  rejection, IMU semantic configuration bounds and disarmed sonar boot/restart.
- `gui-layout-tests.json`: all five pages checked at 800×600, 1024×768,
  1366×768 and 1920×1080, in independent Qt processes at 100%, 125% and 150%
  scale. Widget rectangles, label/control overlap, horizontal scrolling and
  long readiness messages are checked. This is offscreen evidence, not a test
  of every Windows monitor/font configuration.
- Broker/GUI suites pass **13 general + 7 manual + 10 diagnostic checks**.
  They use temporary loopback brokers with synthetic measurements and never
  contact the real robot. The general integration test runs its UI timer at
  20 ms to inspect one-shot IMU data before the 100 ms sample-age limit;
  production uses 100 ms refresh, covered by separate age-expiry tests.
- Both newly linked UF2 images are byte-verified against their ELF files and
  source hashes. Assessment static main RAM is **66,956 bytes**; manual bench
  is **66,972 bytes**. The 39-record/351-member ABI inventory and 105-byte full
  telemetry payload are unchanged. Exact flash sizes/hashes are in manifests.
- Sonar acquisition starts enabled after restart for operator-confirmed wiring;
  no repeated USB confirmation is required, and motion still starts disarmed.
- The new width value is an explicitly assumed edge-midpoint acoustic estimate,
  separate from sampled span and unverified physical width. A stationary servo
  still invalidates the assumed angle geometry; no software result here proves
  that this user's servo has begun rotating.

See `docs/GUI_REFRESH_20261028.md` and the labelled synthetic
`telemetry_gui/dashboard-ultrasonic-1366-preview.png` for the current workflow.

28 October auto-scan, calibration and manual feedback update (previous batch):

- **38 native programs / 6 Python programs pass**, including **82 GUI cases**.
  New real-driver/model tests cover PWM register diagnosis, scheduling, IMU
  candidate calibration and the actual motion/PID path through mocked motors.
- **39 isolated broker checks pass**: 13 general, 7 manual, 10 diagnostics and
  9 new feature checks. `features-gui-integration.json` records binary automatic
  scan settings, fresh acknowledgements, calibration results/retained failures,
  no automatic commands on reconnect, missing-ACK handling and archived frames.
- `gui-layout-tests.json`: 100%, 125% and 150% Qt scale, with all five pages at
  800×600 through 1920×1080, sensor workflows and long rejection explanations.
- `scan-timing-model.json`: successful synthetic immediate-echo model **4308 ms**,
  partial **4432 ms**, no-echo **6540 ms**. Physical durations are unmeasured;
  current firmware reports its actual acquisition elapsed/duration values.
- Current protocol: **1022 meaningful bits / 128 bytes / 2 zero padding bits**;
  old 105-byte v3 and 102-byte v2 frames remain readable. Heartbeat stays11 bytes.
  The same-field compact JSON fixture is **2067 bytes**, a93.81% binary payload
  reduction, excluding transport/topic overhead.
- Cortex-M0+ ABI: **40 records / 385 members**. RobotState400→184 bytes;
  RobotCommand24→8; calibration status32→8. These are same-source scalar record
  comparisons, not summed whole-program RAM savings.
- Static main RAM: **67,060 bytes assessment / 67,076 bytes bench**. The whole
  feature update adds104 bytes versus the previous verified local images;
  `feature-overhead.json` states that comparison's scope. Heap/stack runtime
  high-water and physical deadlines remain unmeasured.
- Both UF2 images match their ELF bytes and final application source hashes.
  No physical board was programmed, powered, scanned, calibrated or driven by
  these tools. A correct PWM register image does not establish a working servo.

Start with `docs/AUTO_SCAN_AND_CALIBRATION.md`. Full field/range/ABI evidence
remains in the representation CSV/JSON files and both firmware manifests.

28 October directional controls, heartbeat reliability and stable IMU readouts
(previous batch):

- **112 GUI unit cases pass**, including real-widget hold cancellation, bounded
  last-valid IMU display, invalid-height clearing, SUBACK failure reasons,
  reconnect needing new full telemetry, and observed sonar boundary annotations.
- **38 native programs / 6 Python programs pass.** The actual network-owner
  module is tested for full-buffer heartbeat failures/retries, unchanged sequence
  on failure, bulk-traffic priority, cross-core skew at 1/20/21 ms and stale data.
- **39 broker/GUI checks pass** (13 general, 7 manual, 10 diagnostic, 9 features).
  The manual test now sends actual Qt D-pad mouse press/release events through
  isolated Mosquitto and checks each returned signed motor target. Its robot is
  a PC fixture; actual firmware actuation remains covered by host models only.
- Layout checks pass at 100/125/150% Qt scaling; synthetic 1024/1366 previews
  show the persistent directional pad and separate IMU validity/age fields.
- Both newly built UF2s match ARM ELF/source hashes. Assessment SHA256 starts
  `45391c8b`; bench starts `53821cca`. Static RAM remains 67,060 / 67,076 bytes;
  telemetry remains 1022 bits / 128 bytes. No protocol expansion was needed.
- The user's screenshot reports a 4.84 s firmware scan duration, an expired
  25.7 s profile and Auto scan OFF. This is user-provided UI evidence, not a
  measured physical sweep or verified shaft rotation. Equal-range arcs and
  missing background edges still cannot establish a calibrated object width.

No tool flashed, drove, calibrated or actuated the real robot. The matching
manual image and restart steps are in `docs/GUI_REFRESH_20261028.md`.

28 October stable sensor cells, telemetry priority and calibration checks
(current batch; supersedes earlier GUI/broker counts):

- **127 GUI cases, 38 native programs and 6 Python programs pass.** The native
  network regression first failed with smaller diagnostics consuming room after
  a full-frame publish failure. It now passes in assessment and bench builds:
  full-frame retry is bounded at 50 ms and debug drain pauses until it queues.
  A second regression simulates 250 ms preemption while copying the bridge;
  freshness uses a post-copy clock and accepts the genuinely new snapshot.
- **40 isolated broker checks pass:** 13 general, 8 manual, 10 diagnostics and
  9 feature checks. The manual suite adds a 23 cm blocker/no-ARM assertion and
  checks completed-profile feedback after a real GUI scan request.
- Held-value regressions reproduce a 1.3 s gap and invalid range/encoder/IR data.
  Cells retain values, separate statuses expose the problem, raw snapshots remain
  unchanged, and stale data cannot enable manual control or a scan request.
- Passive calibration tests cover repeated UI/status packets, distinct forward
  acquisitions, ten-reading statistics, rejected spread, timeouts, boot changes,
  fresh deferred captures, IR contrast per sensor and retained previous results.
- Layout validation passes at 100/125/150% Qt scaling. Current synthetic previews
  include the per-sensor menu/dialog and range/telemetry information on the D-pad.
- Rebuilt assessment UF2: **866,304 bytes**, SHA256
  `8500c80ed4f1f6396e78dce4356b3243b36b8f652304d7dfbda3a5dfe6106240`.
  Bench UF2: **869,376 bytes**, SHA256
  `37009ac895d33e60275e324488a9f5afa10df36cdc92e76031355dfe5868c6ec`.
  Static main RAM remains **67,060 / 67,076 bytes**; full telemetry remains
  **1022 bits / 128 bytes**. The new network retry flag fits its existing bitfield.

The screenshot's 23 cm and 1.3 s values are user-provided observations. The
backpressure reproducer uses mocked lwIP transport. No RF improvement, servo
movement, calibration accuracy or wheel response is claimed as physically tested.
# 3 November: separate local line-follow diagnostic

Current results are in [line-follow-test-results.json](line-follow-test-results.json)
and the three image manifests. These supersede historical counts and hashes below.

The later [user hardware observation](line-test-user-observation.md) records
reported short line following and stopping. The captured log starts after the
run, so the five-second cutoff and exact stop trigger remain unverified. It also
prompted a PC decoder correction: states 12–14 must not be classified as manual
mode. That correction passes the C-frame regression and host suites; all UF2
bytes and motor behaviour are unchanged, so reopening the GUI is sufficient.

- All **40 native programs / eight Python programs** pass, including **131 GUI
  cases**, ten release checks and three C-produced line-state frames decoded by
  Python. Strict native compilation/syntax checks also pass.
- The real local-start, debounced button, navigation, motion/PID and telemetry
  encoding functions are exercised with synthetic clock/GPIO/encoder feedback
  and an actuator sink. Tests cover held GP20 at startup, GP21, no second run,
  lost line, stale acquisition, IMU/encoder rejection, deadline wrapping, and a
  deadline arriving between the motion snapshot and the final actuator check.
- All **40 isolated MQTT broker checks** pass (13 general, eight manual, ten
  diagnostic, nine feature). These use loopback brokers and synthetic Pico data;
  they never connect to the LAN broker or physical robot.
- Layout tests pass at 100%, 125% and 150% Qt scaling. The line profile additionally
  passes all five pages at 800x600, 1024x768 and 1366x768 (15 checks). The labelled
  [line-test preview](line-test-dashboard-synthetic.png) contains synthetic data.
- All three ARM ELF/UF2 pairs are verified, including linked mode, RP2040 block
  contents, source hashes and reserved configuration sectors. The line image is
  **862,720 bytes / 1,685 blocks / 67,060 bytes static main RAM**. Its SHA256 is
  `77243148dfe6bfec15b355eb98b1fc7e3214a244a46ce22b74c4ea91ccb5597d`.
- The 40-record ARM ABI inventory measures `RobotState` at **184 bytes** versus
  **400 bytes** for the controlled same-order scalar reference. Telemetry remains
  **1022 meaningful bits / 128 bytes**. This is a record/linked-image comparison,
  not a historical whole-program RAM saving or physical stack measurement.

The new image is a local GP20-started, one-run-per-boot diagnostic with a five-second
deadline, 4 cm/s straight target, wheel targets capped at 5 cm/s and 25% PWM cap.
It has **no ultrasonic obstacle protection**. Assessment and MQTT bench guards
remain in their own profiles. The ultrasonic echo fault itself is not fixed by
this diagnostic. Physical direction, line thresholds, PID response, speed,
stopping latency and course operation still require hardware testing. No tool
flashed or actuated the robot. Follow [the manual guide](../docs/LINE_FOLLOW_TEST.md).
# Current five-point obstacle scan verification

The latest release evidence is [coarse-scan-results.json](coarse-scan-results.json),
the three firmware manifests and [the manual test guide](../docs/OBSTACLE_COARSE_SCAN.md).
These results supersede earlier recorded counts and hashes.

- **40 native programs / nine Python programs pass**, including **133 GUI cases**,
  six new mission scan scenarios and actual acquisition-to-C-encoder-to-Python
  valid/partial/no-echo profile checks. Legacy full/fine diagnostic scenarios pass.
- The coordinator waits for stopped wheels, no active motion and the correct
  STOP acknowledgement before one request. Tests verify the five angles in order,
  recentering, a two-second no-restart hold, invalid samples, PWM faults, and
  cancellation after filtering but before the next-angle write. GP21 and
  navigation faults disable automatic diagnostic scanning.
- **40 isolated broker checks pass.** All traffic stays on loopback with synthetic
  fixtures. Layout checks pass at 100/125/150% scaling, plus 15 coarse-frame page/
  size combinations. [The coarse preview](coarse-scan-synthetic.png) displays a
  synthetic C-generated frame, not a physical sensor measurement.
- All three ELF/UF2 pairs pass linked-mode, source/hash, RP2040 payload and reserved
  configuration-sector checks. Full-system UF2 is **867,328 bytes**, SHA256
  `2265ae14f2e805f7d7574b3b1ef41f3d4400e4a53e504ee5cdbe6521f8109872`.
  Static main RAM remains **67,060 / 67,076 / 67,060 bytes** for full/bench/line.
- The Cortex-M0+ ABI still measures 40 records / 387 members. No shared record
  member or wire bit was added: full telemetry remains **1022 bits / 128 bytes**.
  Coarse returns occupy five existing slots; the other eight stay unknown.

The user reported line following and obstacle stopping around 23–24 cm. The new
physical five-angle sequence, echo accuracy and shaft settling have not yet been
verified on the robot. Modeled scan times are not hardware timings. No tool
flashed the board or actuated the robot. This release intentionally holds after
the coarse mission scan instead of performing an automatic detour.

# Current coarse + targeted fine verification

This release supersedes the coarse-only behaviour and image hashes above.
See [fine-scan-results.json](fine-scan-results.json), the three current manifests,
and [the manual two-stage test guide](../docs/TWO_STAGE_SCAN.md).

- **40 native programs and nine Python suites pass**, including **137 GUI tests**.
  The real acquisition task is exercised with simulated echoes and clock: five
  coarse angles followed by five distinct 5-degree fine positions, median-of-three
  outlier rejection, bounded retries, missing coarse/fine echoes, equal coarse
  ranges, both end windows and cancellation during or between the two stages.
  The active targeted result holds/disarms rather than authorising bypass.
- **42 loopback broker checks pass**: 13 general, eight manual, ten diagnostics
  and eleven feature/targeted checks. Actual 135-byte frames reach the GUI's F1–F5
  readings, localisation, separate purple points and 0–10 progress. Legacy
  128-byte revision-1 and older frame decoding remains supported.
- Qt tests pass at **100%, 125% and 150% scaling**. The separate
  [fine preview](fine-scan-synthetic.png) is an offscreen rendering of a synthetic
  frame generated by the actual C acquisition/encoder; it is not a physical scan.
- Full-system UF2 is **868352 bytes**, SHA256
  `6e6e9cdf6be2e0ae78d3354b794543af4d0d368446127b3b15a75fbce0024cce`.
  Full/bench/line static main RAM measures **67076 / 67092 / 67076 bytes**.
  Each image passes ELF-to-UF2, source/hash, mode and reserved-sector checks.
- The ARM ABI inventory measures **40 records / 390 members**. RobotState is
  **192 bytes**, versus **416 bytes** in the controlled same-order scalar
  reference. That comparison is not a historical whole-program RAM saving.
  Telemetry uses **1075 meaningful bits / 135 bytes**, compared with **2162 bytes**
  for identical ordered raw fields as compact JSON; framing overhead is excluded.
  The new scan flag/window/five medians add 53 meaningful bits and seven wire bytes.

The user reports line following, stopping around 20–23 cm, and servo movement
working after correcting a loose plug. New fine angles, physical settling, echo
accuracy and localisation accuracy remain unverified. Model times in the JSON
are simulated, not hardware timings. No tool flashed or actuated the robot.

# Current Stage 3 obstacle-profiling verification

The current images now compute Stage 3 after the mission fine window. This
supersedes the prior fine-only release hashes above. See
[profiling-results.json](profiling-results.json) and
[the Stage 3 manual guide](../docs/STAGE3_OBSTACLE_PROFILING.md).

- **41 native programs / nine Python suites pass**, including **146 GUI cases**.
  A new pure fixed-point profiler combines actual coarse/fine measurements;
  independent host trigonometry checks widths at 60 synthetic distances. Three
  actual acquisition-task/C-encoder/Python fixtures cover a bracketed width,
  a missing edge and a final return-to-centre PWM fault. The user's wide-target
  log is replayed and correctly keeps the unobserved edge unresolved.
- **44 isolated broker checks pass**: 13 general, eight manual, ten diagnostics,
  thirteen feature/profiling. The GUI shows nearest-surface bearing/range/x/y,
  conditional front-face centre, uncalibrated width, observed span, edge brackets
  and specific rejection reasons. Known or latched PWM faults suppress current
  geometry even if registers subsequently recover.
- Qt layout checks pass at **100%, 125% and 150%** scaling. The
  [Stage 3 preview](profiling-synthetic.png) is rendered from a synthetic frame
  produced by the real C acquisition/encoder, not a physical target measurement.
- Full-system UF2 is **872448 bytes**, SHA256
  `85c35a5b56875cebfe8969aa5207f901e9eff34d24eca9c0b51d7b51edb778d3`.
  ELF/UF2, source/hash, mode, reserved-sector and linked-profiler checks pass for
  all three rebuilt profiles. Full/bench/line static main RAM remains
  **67076 / 67092 / 67076 bytes**.
- No new retained member or wire field: **40 records / 390 members**, RobotState
  **192 bytes versus 416** in the controlled scalar reference; telemetry remains
  **1075 meaningful bits / 135 bytes**. The new bounded calculation uses transient
  packed observations and native Q15 arithmetic workspace. This is not a measured
  physical stack high-water or timing claim.

The robot remains stopped/disarmed after profiling; no bypass is authorised.
Estimated acoustic width is conditional on two observed edge transitions and a
flat-face model. The displayed angular bracket excludes uncalibrated acoustic
beam/shaft/mounting errors and is not an accuracy guarantee. Physical localisation,
width accuracy, stack high-water and stopping behaviour require hardware tests.
No tool flashed, drove or actuated the robot.

# 14 November 2026 Buddy 4 representation refresh

`tools/measure_representation.py` was re-run (Arm GNU Toolchain 15.3.Rel1) after the
Buddy 4 integration and its minimum-bit correction (Option B). Only the seven Buddy 4
records changed: `imu_sample_t`, `imu_monitor_config_t`, `imu_monitor_t`,
`buddy4_snapshot_t`, `buddy4_report_t`, `lsm303dlhc_t` and `buddy4_t` now measure
**56 / 36 / 248 / 72 / 48 / 24 / 384 bytes**. The inventory is **40 records /
436 members**. Every other record, the 1075-bit / 135-byte telemetry frame, the
heartbeat, commands and diagnostic frames are unchanged. The compiler metadata in
`representation.json` and the two `.s` probes now identifies Arm GNU Toolchain
15.3.Rel1 (macOS) instead of the earlier team toolchain, Arm GNU Toolchain 15.2.Rel1
on Windows; the 33 non-Buddy 4 records measure identically with both.
`representation.json` also holds the current Buddy 4 header hashes. The script now
states the declared ranges of five Buddy 4 members, marks the IMU-only odometry
tracker and skips conditional-compilation lines in `buddy4_t`.
Option B itself saved no RAM; see [the Buddy 4 CR1 evidence](../docs/BUDDY4_CR1_EVIDENCE.md).
`firmware_manifest.json`, and the `linked_firmware_snapshot` copied from it, were not
regenerated and still describe the 3 November image. No robot was flashed or driven
for this refresh.
