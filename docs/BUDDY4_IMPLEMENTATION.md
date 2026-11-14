# Buddy 4 — IMU subsystem: implementation and validation

**Status:** Software integration reviewed 14 November 2026; Buddy 4 minimum-bit correction ("Option B") applied the same day. This document describes the Buddy 4 implementation integrated against Team Main `11bafb0` (3 November 2026). It supersedes the earlier Buddy 4 standalone/October merge instructions. The repository source is authoritative if it changes after this review.

**Scope:** Buddy 4 owns LSM303DLHC sensing, stationary calibration, pitch/roll/heading, heading-derived turn rate, motion and sudden-impact indications, hump detection, experimental hump height, IMU validity/fault reporting, and IMU-specific test coverage. Motion control, PID, motor safety, navigation, and the shared encoder driver remain with the other buddies; this document does not supersede their interfaces.

## Hardware and processing

- Target: Raspberry Pi Pico W (RP2040), µT-Kernel 3.0. The LSM303DLHC is connected to I2C0 on **GP4 SDA / GP5 SCL**. `app_program/buddy4_utk.c` rotates the mounted sensor axes into the vehicle frame.
- The LSM303DLHC has an accelerometer and magnetometer, **not a gyroscope**. Pitch and roll depend on accelerometer data; heading and heading-derived turn rate depend on magnetometer data and can be affected by nearby motors, wiring, and steel.
- On startup, Buddy 4 initializes the driver and attempts a **200-sample stationary, near-level calibration**. Unacceptable pose, spread, nonfinite values, or sensor faults reject the candidate; calibration is not a six-position scale/misalignment calibration.
- The Buddy 4 task has priority **8** and uses a µT-Kernel cyclic release every **10 ms (nominal 100 Hz)**, with an event flag for wake-up. It tracks execution duration, release lateness, overruns and missed releases. A configured 10 ms period does **not** prove deadline compliance under full system load.
- Processed IMU values are published through `robot_shared` / `buddy4_data` as coherent snapshots with explicit validity, timestamps and fault reporting. Consumers should use those APIs rather than reading the Buddy 4 monitor's mutable state directly.

## Terrain detection and hump height

- Hump processing tracks rising and descending phases, completed versus incomplete results, counters and invalidity conditions. An incomplete crossing is not reported as a completed hump. See `app_program/imu_monitor.c` and `app_program/buddy4_hump_candidate.c` for the current state transitions and thresholds.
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

  | Profile | Before Option B (reviewed 13 November) | After Option B (built 14 November) |
  |---|---|---|
  | Full system | `212eacecdfb5a793b0112e78f195d36c890af57ec3590247fab827a9dee441c2` | `f8a330d608ae71564bcb115d99cb2389b2efa5a0ada17cdbb55b882e823f9689` |
  | IMU-only | `335b3422e82694b742ecaad1b37946c22f86c10abac57e65c31d06fc57f5b33f` | `b45c8da071b386cc813698597a1df6c211b1a0db3125a9e5418efb9c4b4f02b6` |

  The "before" images are the transfer builds (not the older `firmware/` prebuilt copy); a later rebuild reproduced them byte for byte. The "after" images use the same build options. These hashes identify reviewed images; check provenance again if firmware is rebuilt later.

- **Host regression evidence (14 November, macOS clang, `-Werror`):** all **24 Buddy 4 programs pass** before and after Option B (the `test-buddy4` target, the layout report and the IMU decoder test). Of the 56 listed host programs, 53 pass in both trees; the other three are teammate programs that do not compile with macOS clang, identically before and after. Details: [BUDDY4_HOST_TEST_RESULTS.txt](BUDDY4_HOST_TEST_RESULTS.txt). The earlier reference-environment record (318 checks, 306 passing, 73/73 Buddy 4) predates Option B. These are software/host results, not physical validation of deadlines, safety or hump accuracy.
- **Hardware (operator-reported, Option B images, 10 mm hump):**
  - IMU-only: 3/3 completed crossings (9.71, 12.03, 10.23 mm), zero missed releases and read errors, maximum execution 2,642 µs.
  - Full system, run 1: MQTT and dashboard operational, one completed hump reported, zero IMU read errors over an 82.2 s capture. Two missed releases were already counted when the capture started and did not increase; the maximum execution was **13,865 µs, longer than the 10 ms period**. This remains an **unresolved observation**: its cause and time were not established.
  - Full system, run 2 (latest): maximum execution 4,862 µs, maximum lateness 1,109 µs, zero missed releases and zero IMU read errors. One crossing completed at 7 mm; after the operator manually triggered a 200-sample recalibration from the dashboard, another crossing completed at 11 mm, and the maximum completed height updated from 7 to 11 mm. The run-1 overrun did not recur; that is not proof it is resolved, and the height change is not attributed to the recalibration.
  - Execution is elapsed time including preemption and mutex waits; execution, lateness and missed releases are since-boot totals. Heights remain experimental. Details: [BUDDY4_CR1_EVIDENCE.md](BUDDY4_CR1_EVIDENCE.md).

## Remaining physical validation and handover

Before claiming full-system acceptance, record: stationary calibration on the assembled car; continuous 10 ms timing under concurrent tasks, including the cause of the run-1 full-system overrun (not seen in the latest run) and a same-conditions comparison with the pre-Option-B image; IMU read/initialization fault and dashboard recovery behaviour; magnetometer interference with motors; one-wheel and both-wheel hump scenarios with measured reference heights; completion/incomplete counts; right-encoder validity; and end-to-end telemetry freshness. Coordinate motor-driven trials and all safety/stop decisions with the corresponding teammate owners.

This record is intentionally limited to verified code paths and documented host evidence. Proposed numerical accuracy targets, hardware outcomes and future team decisions must be recorded as proposals until demonstrated.
