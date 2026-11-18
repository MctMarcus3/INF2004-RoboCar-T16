# Buddy 4 — IMU subsystem: implementation and validation

**Status:** Software integration reviewed 14 November 2026; Buddy 4 minimum-bit correction ("Option B") applied the same day, followed by a heading tilt-compensation correction (also 14 November). This document describes the Buddy 4 implementation integrated against Team Main `11bafb0` (3 November 2026). It supersedes the earlier Buddy 4 standalone/October merge instructions. The repository source is authoritative if it changes after this review.

**Scope:** Buddy 4 owns LSM303DLHC sensing, stationary calibration, pitch/roll/heading, heading-derived turn rate, motion and sudden-impact indications, hump detection, experimental hump height, IMU validity/fault reporting, and IMU-specific test coverage. Motion control, PID, motor safety, navigation, and the shared encoder driver remain with the other buddies; this document does not supersede their interfaces.

## Hardware and processing

- Target: Raspberry Pi Pico W (RP2040), µT-Kernel 3.0. The LSM303DLHC is connected to I2C0 on **GP4 SDA / GP5 SCL**. `app_program/buddy4_utk.c` rotates the mounted sensor axes into the vehicle frame.
- The LSM303DLHC has an accelerometer and magnetometer, **not a gyroscope**. Pitch and roll depend on accelerometer data; heading and heading-derived turn rate depend on magnetometer data and can be affected by nearby motors, wiring, and steel.
- **Heading (corrected 14 November 2026):** heading is tilt-compensated magnetic heading. `app_program/imu_monitor.c` levels the magnetometer vector with the exact inverse of the accelerometer roll/pitch tilt: it undoes roll about x, then pitch about y. Earlier builds, including the Option B images, undid the two rotations in the opposite order, which left a heading error that grows with combined roll × pitch (about 2° at 10° roll plus 10° pitch in the numerical model); single-axis tilt was unaffected. The correction does not change roll, pitch, KINc, hump detection, odometry, thresholds, the 75 Hz magnetometer rate or the stationary calibration. There is no hard/soft-iron magnetometer calibration, and the 100 Hz task can repeat 75 Hz magnetometer samples. Absolute heading accuracy has **not** been physically verified.
- On startup, Buddy 4 initializes the driver and attempts a **200-sample stationary, near-level calibration**. Unacceptable pose, spread, nonfinite values, or sensor faults reject the candidate; calibration is not a six-position scale/misalignment calibration.
- The Buddy 4 task has priority **8** and uses a µT-Kernel cyclic release every **10 ms (nominal 100 Hz)**, with an event flag for wake-up. It tracks execution duration, release lateness, overruns and missed releases. A configured 10 ms period does **not** prove deadline compliance under full system load.
- Processed IMU values are published through `robot_shared` / `buddy4_data` as coherent snapshots with explicit validity, timestamps and fault reporting. Consumers should use those APIs rather than reading the Buddy 4 monitor's mutable state directly.

## Terrain detection and hump height

- Hump processing tracks rising and descending phases, completed versus incomplete results, counters and invalidity conditions. An incomplete crossing is not reported as a completed hump. See `app_program/imu_monitor.c` for the current state transitions and thresholds.
- **Roll-led, single-wheel crossings** use the experimental **KINc** height estimator. It applies two causal filtering stages to roll to compensate for an assumed tilt/IMU-height relationship, and estimates side-height difference from corrected roll and wheel-centre spacing. KINc records a per-crossing status, peak, duration and sample timing; invalid results are reported as unavailable, not silently replaced by an old height value.
- The current configuration in `app_program/buddy4_utk.c` uses a **provisional 111 mm wheel-centre spacing** and `BUDDY4_KINC_IMU_HEIGHT_MM` defaults to an **approximate 135 mm sensor height**. These are assumptions to measure on the actual chassis, not validated calibration constants. Model accuracy depends on crossing geometry, sensor mounting, filtering lag and speed.
- A separate pitch-and-encoder distance estimator exists in `app_program/hump_height.c` for the applicable detector path. Do **not** describe the final one-wheel roll-led height as acceleration double integration, or claim all crossings use an identical height method.
- For Buddy 4's hump validation, `app_program/buddy4_odometry.c` reads **the right encoder only** from the shared encoder snapshot. It supplies that same right-wheel count/scale to both estimator input channels, without changing the encoder driver, motion-control odometry or safety rules. A known left-encoder fault remains a teammate-owned integration dependency.
- Height is **experimental**. Previous hand/hump demonstrations and host tests do not establish centimetre- or millimetre-level accuracy, complete detection reliability, or two-wheel performance.

## Calibration, faults and safe recovery

- A sensor initialization failure, calibration failure or persistent sensor read failure invalidates Buddy 4's current measurements. Shared IMU validity and fault status propagate to the existing safety consumers; Buddy 4 recovery does **not** start motors or restart a stopped mission.
- On the **full-system firmware**, a user may request recovery through the dashboard's **Calibrate** command only when the existing disarmed/stopped/fresh-state safety conditions permit it. Recovery attempts sensor reinitialization and the existing stationary calibration, followed by **three fresh valid processing samples** before clearing invalid status. There is no automatic retry loop while the IMU waits in the recoverable error state; a failed attempt remains invalid.
- Kernel cyclic/event-flag failure is **restart-only** because the periodic release mechanism cannot safely be recovered in the Buddy 4 task. The **IMU-only image has no dashboard**: restart the board to recover from a fault in that profile.
- Runtime recalibration can invalidate a previously working calibration if the new calibration fails. An older dashboard phrase about retaining the previous calibration is not authoritative for this failure path; that wording is a separate Buddy 1 interface issue, not a Buddy 4 algorithm change.
- No modification to other buddies' motor interlocks, left-encoder policy, PID gains, mission control or safety behaviour is implied by this guide.

## Pickup and overturn: shared state bit 5 (15 November 2026)

- Bit 5 of the shared IMU snapshot `state` byte (`app_program/buddy4_data.h`) now means **pickup OR overturn**. Before this change it meant pickup only. `app_program/buddy4_runtime.c` sets it when the existing pickup detector in `app_program/imu_monitor.c` reports a pickup, or when the overturn guard reports the robot as not upright. The pickup detector, KINc, hump-height estimation, calibration, filtering, thresholds and the 100 Hz scheduler are unchanged. `impact_count` still counts pickups only: an overturn does not change it.
- The overturn guard is `app_program/b4_overturn.c`, configured in `app_program/buddy4_utk.h` (`BUDDY4_OVERTURN_*`):
  - The robot counts as **overturned** when it tilts more than 45° from upright for 250 ms.
  - It counts as upright again after staying below 30° for 500 ms.
  - Only samples with acceleration magnitude within 1 g ± 200 mg are used.
  - At start-up, and after more than 100 ms without a valid sample, the robot counts as not upright until it has again been seen upright for 500 ms.
  - The guard is fed every sample the IMU monitor accepts and reads the monitor without changing it.
- **Effect through the unchanged teammate safety path:**
  - While bit 5 is set, the existing `safety_task` stops a running mission with its latched stop. `robot_local_mission_start()` also refuses GP20.
  - After an overturn, the motors stay stopped when the robot is set upright. A new run needs a GP20 press after the robot has been below 30° for 500 ms, bit 5 has cleared and every existing start check passes.
  - No motor, PID, encoder, navigation, safety or GUI code was modified. Only the meaning of the indication that the safety code already reads is extended.
- **Interfaces:** bit 5 keeps its position and width. The shared snapshot, `RobotState`, the 135-byte full robot snapshot and the 8-byte Buddy 4 codec are unchanged in size and layout. Only the private `buddy4_t` task state grows.
- **Test status:**
  - Overturn **detection** was tested on the robot on 15 November 2026 with a display-only IMU-test image (motors disabled). The operator reported the test successful.
  - Overturn-triggered **motor stopping has been tested on the host only, not with powered motors.** The test used a temporary harness, not in the repository, that ran the real Buddy 4, safety, motion and navigation tasks with the motor driver. On the host:
    - the mission stopped within one 10 ms safety cycle of bit 5;
    - the motor command and PWM were zero by the next motion cycle;
    - the stop stayed latched after the robot was set upright;
    - GP20 was refused until the robot had been upright for 0.5 s.
  - The guard's own tests `test_b4_overturn` and `test_b4_overturn_isolation` are part of `test-buddy4`.
- **Limitations:**
  - Teammate GUI text and shared documents still call this indication "impact" (for example the "impact latch active" start blocker). It now also covers overturn.
  - Bit 5 is also set for about 0.5 s after start-up, runtime calibration or an IMU data gap, until the robot is confirmed upright. During that time starts are refused and the diagnostics IMU event is reported as a warning.
  - The pickup indication is a short transient (300 ms hold). The motors stay stopped after a pickup, but once the indication clears, a deliberate GP20 press is accepted even while the robot is still held off the floor. The pickup algorithm was intentionally left unchanged.
  - Timing of the integrated full-system image has not been measured on hardware.

## Interfaces and binary representation

- `app_program/buddy4_data.*` defines the shared IMU snapshot, timestamp/fault/validity handling and synchronization; consumers must respect freshness and invalid status.
- `app_program/buddy4_codec.*` implements a separate **8-byte versioned Buddy 4 IMU codec** for its own tests and encoding contract. Its packed measurement uses six pitch-code bits plus two hump-state bits, with explicit unavailable/out-of-range codes. This is **not** a claim that all robot telemetry occupies eight bytes.
- The active Buddy 1 full-system telemetry task (`app_program/task_telemetry.c`) builds the **135-byte full robot binary snapshot** through `robot_full_encode()` (`app_program/robot_protocol.h`, `ROBOT_FULL_BYTES`). Do not present the old dedicated `robocar/imu` payload as the sole live production telemetry path without fresh on-device evidence.
- KINc's detailed per-crossing diagnostics are console-side results, not a claim that all such details are in the shared snapshot or MQTT payload. Changes to cross-buddy wire formats require coordination with their owner.
- **Change Requirement 1 (Option B):** twelve over-wide KINc and odometry-tracker fields were narrowed in place to their minimum widths (for example the wheel-spacing and IMU-height settings from 16 to 9 bits). The two settings are written only through saturating setters with build-time range checks, so an out-of-range value is still rejected or disabled instead of wrapping. Record sizes, linked RAM and every message are unchanged (0 bytes saved); flash grew by 264 bytes (full system) and 280 bytes (IMU-only). `left_invalid` is unchanged. Ranges, measurements and test evidence: [BUDDY4_CR1_EVIDENCE.md](BUDDY4_CR1_EVIDENCE.md).

## Build profiles and verification

- **Full system:** normal Team Main-based application with the Buddy 4 task plus teammate tasks. The existing full-system build recipe is `tools/build_full_system.ps1`; follow that project's environment requirements rather than the obsolete October standalone build commands.
- **IMU-only test:** `BUDDY4_IMU_TEST=1` in `build_make/pico_rp2040.mk`, with `BUDDY1=0` and `WIFI=none`, starts the Buddy 4 task/diagnostics while motors remain stopped. Encoder capture is used for safe hand-pushed hump checks; motion/navigation drive tasks are not started. The IMU-only profile is **not** a full robot integration test.
- Firmware outputs:

  | Profile | Before Option B (reviewed 13 November) | After Option B (built 14 November) | Heading correction (built 14 November; current) |
  |---|---|---|---|
  | Full system | `212eacecdfb5a793b0112e78f195d36c890af57ec3590247fab827a9dee441c2` | `f8a330d608ae71564bcb115d99cb2389b2efa5a0ada17cdbb55b882e823f9689` | `10e4c5fc31183a3b62ab4c266f9073cd5088c2fc0c1c3858e841ddd77ea3ab10` |
  | IMU-only | `335b3422e82694b742ecaad1b37946c22f86c10abac57e65c31d06fc57f5b33f` | `b45c8da071b386cc813698597a1df6c211b1a0db3125a9e5418efb9c4b4f02b6` | `16f129b307f01f5f77ffd55662b73d4d9a428135e0732d0c6aec7152c3667e34` |

  The "before" images are the transfer builds (not the older `firmware/` prebuilt copy); a later rebuild reproduced them byte for byte. The Option B and heading-correction images use the same build options. The Option B column remains the Change Requirement 1 record. The heading-correction images were rebuilt from the current source and match the verified prototype byte for byte. Compared with the Option B images, static RAM is unchanged (67,324 B full system, 25,096 B IMU-only), flash `.text` is 40 B smaller for the full system (438,364 B) and 48 B smaller for IMU-only (126,701 B), and only `imu_monitor_update` changed (6,344 → 6,300 B). These hashes identify reviewed images; check provenance again if firmware is rebuilt later.

- **Host regression evidence (14 November, macOS clang, `-Werror`):** all **24 Buddy 4 programs pass** before and after Option B and after the heading correction (the `test-buddy4` target, the layout report and the IMU decoder test). Of the 56 listed host programs, 53 pass in every tree; the other three are teammate programs that do not compile with macOS clang, identically in each. With the correction, `test_imu_numeric` checks **107,100 orientations** generated with one physically consistent rotation for gravity and the magnetic field, including five vertical-field cases (0 and about ±15° and ±45° inclination); maximum errors are pitch 6, roll 11 and heading 35 centidegrees. The Option B run used the earlier 21,420 horizontal-field fixtures (heading 21 centidegrees), whose generator matched the old rotation order. Traces of the Buddy 4 test programs show KINc, hump, odometry, roll and pitch outputs unchanged by the correction; only heading, turn rate and the motion event differ, and only once roll and pitch are both non-zero. Details: [BUDDY4_HOST_TEST_RESULTS.txt](BUDDY4_HOST_TEST_RESULTS.txt). The earlier reference-environment record (318 checks, 306 passing, 73/73 Buddy 4) predates Option B. These are software/host results, not physical validation of deadlines, safety, heading or hump accuracy.
- **Hardware (operator-reported, Option B images, 10 mm hump):**
  - IMU-only: 3/3 completed crossings (9.71, 12.03, 10.23 mm), zero missed releases and read errors, maximum execution 2,642 µs.
  - Full system, run 1: MQTT and dashboard operational, one completed hump reported, zero IMU read errors over an 82.2 s capture. Two missed releases were already counted when the capture started and did not increase; the maximum execution was **13,865 µs, longer than the 10 ms period**. This remains an **unresolved observation**: its cause and time were not established.
  - Full system, run 2 (latest): maximum execution 4,862 µs, maximum lateness 1,109 µs, zero missed releases and zero IMU read errors. One crossing completed at 7 mm; after the operator manually triggered a 200-sample recalibration from the dashboard, another crossing completed at 11 mm, and the maximum completed height updated from 7 to 11 mm. The run-1 overrun did not recur; that is not proof it is resolved, and the height change is not attributed to the recalibration.
  - Execution is elapsed time including preemption and mutex waits; execution, lateness and missed releases are since-boot totals. Heights remain experimental. Details: [BUDDY4_CR1_EVIDENCE.md](BUDDY4_CR1_EVIDENCE.md).
- **Hardware (operator-reported, corrected IMU-only image, 14 November; first test of the heading correction):**
  - Automatic stationary startup calibration completed. Maximum execution 2,581 µs, maximum lateness 175 µs, zero missed releases and zero sensor read errors (since-boot totals, measured as above).
  - Mean heading was about 92.44° level, 93.05° in a combined pitch-and-roll tilt and 94.58° after returning to level. The tilted mean lies between the two level means. The returned-level mean heading differed from the initial baseline by 2.14°. Because the source of this difference was not established, the physical test does not independently establish tilt-compensation accuracy. The mathematical correction is supported by numerical testing, while physical heading accuracy remains unverified.
  - The test had no independent heading reference and does **not** establish absolute heading accuracy. Turn-rate noise remained observable. The full-system image with the correction has not been hardware-tested.

## Remaining physical validation and handover

Before claiming full-system acceptance, record: stationary calibration on the assembled car; continuous 10 ms timing under concurrent tasks, including the cause of the run-1 full-system overrun (not seen in the latest run) and a same-conditions comparison with the pre-Option-B image; IMU read/initialization fault and dashboard recovery behaviour; magnetometer interference with motors; absolute heading against an independent reference, the cause of the level-to-level heading change in the first corrected-image test, and turn-rate noise; a full-system run of the heading-correction image; one-wheel and both-wheel hump scenarios with measured reference heights; completion/incomplete counts; right-encoder validity; and end-to-end telemetry freshness. Coordinate motor-driven trials and all safety/stop decisions with the corresponding teammate owners.

This record is intentionally limited to verified code paths and documented host evidence. Proposed numerical accuracy targets, hardware outcomes and future team decisions must be recorded as proposals until demonstrated.
