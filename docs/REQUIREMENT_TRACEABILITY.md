# CSC16 integrated requirement traceability

Reviewed 27 October 2026. The active application integrates all five buddies in C
under the existing Pico W ÂµT-Kernel 3 SMP port. Software implementation and host
verification are substantially ahead of physical verification. **The
newly rebuilt firmware images have not been flashed during this update.** The
user previously flashed the initial image: supplied screenshots show live Pico
MQTT/heartbeat, encoder/IR/IMU reports and a fresh forward sonar reading. Those
observations establish data-path evidence, not accuracy or complete autonomy.
Passing host tests or producing a UF2 does not establish course
completion, sensor accuracy, PID tuning, timing compliance, or safe clearance.

## Sources and applicability

Paths to supplied documents below are relative to this repository's `docs/`
directory; those documents are workspace inputs rather than generated evidence.

| Source | Applicable interpretation |
|---|---|
| [Project Write-up](../../../Project%20Write-up.pdf) | Autonomous line, barcode, hump and obstacle mission; C, Pico C SDK, ÂµT-Kernel and Robo Pico platform; five subsystem responsibilities and integration. |
| [Week 6 design review](../../../Robo-Car%20Project/Week_6_Design_Review_Template.docx) | FR1â€“FR28 and NFR1â€“NFR17 below; external replaceable broker, desktop GUI, diagnostic/configuration commands, autonomous control independent of communication. Its starred Buddy 5 accuracy/reliability/scan values remain provisional targets requiring measurement. |
| [CSC16 post-Tribunal review](../../../Robo-Car%20Project/CSC16_PostTri1.docx) and supplied handoff notes | Compact binary interfaces, explicit lengths, per-owner faults, coherent snapshots and separate freshness; GPIO conflict resolution; no raw dynamic PWM streaming. The document includes proposals and AI critiques as well as decisions; its claims of working code are not physical test evidence. |
| [Change Requirement 1](../../../Change%20Requirement%201.docx) | **Applies to CSC16:** minimum-bit application representation throughout state, sensing, faults, ISR/task exchange, inter-task data and binary MQTT; safe access; representation, RAM/message comparisons and correctness/performance evidence. |
| [Change Requirement 2](../../../Change%20Requirement%202.docx) | Names AAI04, AAI13, AAI16, CSC21 and SE19. Their fixed-point-only, no-heap, Protocol Buffers, TinyML and end-to-end-encryption changes do **not** apply to CSC16. Integer/fixed-point processing here is an implementation choice supporting CR1. |
| [Change Requirement 3](../../../Change%20Requirement%203.docx) | Names SE06, IS18, IS31, AAI11, AAI15, AAI17, CSC09 and SE16. CSC16 is not listed; **SE16 is a different group**. The existing ÂµT-Kernel SMP architecture is nevertheless retained. |
| [Robo Pico datasheet](../../../Robo%20Pico%20Board%20Datasheet.pdf), wiring photos and source pin map | Establish board functions and candidate wiring, not electrical proof of the actual sensor connections. The sonar ECHO level remains unconfirmed. |

The full-system entry point is [app_main.c](../app_program/app_main.c). Historical
Buddy 5 bench code is explicitly selected only by
`ROBOT_BUDDY5_ULTRASONIC_TEST`; the full-system build leaves that and the offline
wheel test disabled. The older 26-byte vehicle and 8-byte IMU codecs remain for
archived diagnostics/tests; **the active full-system MQTT schema is version 3,
128-byte telemetry and 11-byte heartbeat**. The Tribunal's eight-byte total-frame
target was explicitly provisional and cannot hold the current required fields.

Where drafts conflict, the implemented contract uses the documented ranges in
[MINIMUM_BITS.md](MINIMUM_BITS.md) and
[robot_wire_fields.def](../app_program/robot_wire_fields.def): signed measured and
target speeds retain 0.1 cm/s precision; Code39 needs six bits for its supported
symbols; nine navigation states need four bits. The original five fault bits are
kept; line loss is an explicit navigation state with bounded recovery rather
than the later proposed sixth fault bit/150 ms ladder. These choices require
team review alongside physical recovery tests; proposals are not silently
presented as already validated requirements.

## Status and evidence scope

**Implemented** means present in the active source. **Software-tested** means the
identified host/model/PC test passed. **Hardware-verified** requires observations
from this integrated image on this robot; no row below currently has that status.
**Unverified** includes all physical performance targets and the explicit partial
requirements below.

The reproducible [host test record](../validation/host-tests.json) reports 34 native
programs and six Python programs, including 51 desktop unit tests. Native tests
use host models/mutexes/mock peripherals, not RP2040 electrical inputs or scheduler
timing. [PC integration evidence](../telemetry_gui/integration-results.json)
records 13 checks using real local Mosquitto brokers, Paho, the binary simulator
and offscreen PySide6. One broker requires authentication; tests include broker
switch/restart, malformed data, stale/invalid measurements, liveness and queue
bounds. Its source is explicitly `simulator`, not a Pico.

The [firmware manifest](../validation/firmware_manifest.json) records linked
subsystems, build configuration, ELF/UF2 consistency, hashes and static memory.
It describes `build_make/robocar_full_system.uf2`; it is build evidence only.
Consult its timestamp/hash for the exact artifact being flashed.

## Functional coverage

| Requirement | Implemented in active source | Software-tested evidence | Still unverified / partial |
|---|---|---|---|
| FR1â€“FR3: autonomous coordination, network independence, subsystem interfaces | Navigation owns movement requests, Motion owns motor writes, Safety overrides; protected processed snapshots; no Wi-Fi/MQTT status prerequisite for navigation. See [navigation_logic.c](../app_program/navigation_logic.c), [robot_navigation.c](../app_program/robot_navigation.c), [task_motion.c](../app_program/task_motion.c). | `test_navigation_integration`, `test_motion_feedback`, `test_robot_state`, `test_robot_shared`; mocked network loss/recovery. | Real autonomous course, safety stopping distance, simultaneous full-load sensing/network failures. |
| Buddy 1 FR4â€“FR9: Wi-Fi, MQTT, topics, heartbeat, diagnostic commands and recovery | Network-owner context for radio/lwIP, bounded binary command bridge, session/sequence metadata, LWT, retry state machines. [buddy1_network.c](../app_program/buddy1_network.c), [buddy1_kernel.c](../app_program/buddy1_kernel.c). MQTT supports status, telemetry-period and mapping configuration; no remote start/drive/stop. | `test_wifi_retry`, `test_buddy1_network` (mock transport), `test_buddy1_bridge`, binary codecs and framing tests; real PC brokers exercise the matching simulator/client. | Pico radio/DHCP/DNS/authentication, reconnect timing on real Wi-Fi, professor's broker and actual Pico-to-GUI exchange. |
| Buddy 1 FR10â€“FR11: matching desktop GUI and replaceable broker | Native [PySide6 GUI](../telemetry_gui/dashboard.py), all-five telemetry panels and scan plot; broker connectivity separate from robot heartbeat; missing/invalid/stale values unavailable. Profile editing and USB provisioning support Wi-Fi, host, port, authentication and all topics without rebuild. | 18 desktop units and 13 PC integration checks, including authentication, custom topics, stale callbacks, retained/replayed data, session reboot and bounded callback queue. Actual rendered preview in GUI folder. | Physical USB COM-port provisioning and live firmware display; school WLAN routing/client isolation/firewall configuration; assessment network access. |
| Buddy 2 FR12â€“FR14: actuation, feedback and closed loop | Independent wheel controllers, quadrature encoders, signed speed/distance, encoder-based distance/turn requests, deadlines, bad-transition tolerance, stall/safety stop. [motion_plan.c](../app_program/motion_plan.c), [encoder.c](../app_program/encoder.c), [task_motion.c](../app_program/task_motion.c), [pid.c](../app_program/pid.c). | `test_encoder`, `test_pid`, `test_speed_loop` (unequal simulated motors), `test_motion_feedback`, `test_navigation_integration`. | Direction/polarity, counts per metre, wheel slip, track width, load-dependent PID gains, stopping/braking, repeatable turns/distance and straight-line trails. Existing calibration constants are starting values. |
| Buddy 3 FR15: line position and following | Two line inputs, stable-sample filtering, explicit lost state, differential speed requests and bounded search/recovery. [robot_navigation.c](../app_program/robot_navigation.c), [navigation_logic.c](../app_program/navigation_logic.c). | Simulated line following, loss, recovery and stable reacquisition in `test_navigation_integration`. | Black/white polarity, lighting and maximum-speed tracking. Two digital line sensors provide a **junction candidate**, not demonstrated junction topology or course geometry. |
| Buddy 3 FR16â€“FR17: barcode decoding and navigation instructions | GP7 edge capture, bounded ISR/task ring, encoder-normalized widths, framed Code39 validation and action mapping. Default A/B/C/D = left/right/straight/U-turn, with 1/2/3/4 aliases. [barcode.c](../app_program/barcode.c), [barcode_decode.c](../app_program/barcode_decode.c), [robot_actions.c](../app_program/robot_actions.c). | `test_barcode_capture` producer/consumer stress, overflow recovery and framed spatial fixtures; navigation mapping and motion tests. | Printed barcode dimensions/contrast, pulse quality, maximum edge rate and interrupt latency under MCU load; physical Aâ€“D manoeuvres. Invalid/dropped captures are not navigation commands. |
| Buddy 4 FR18â€“FR19: sensor, calibration and orientation | LSM303DLHC accelerometer/magnetometer, stationary calibration with rejection/retry, integer orientation and heading-derived turn rate; no gyroscope assumed. [buddy4_runtime.c](../app_program/buddy4_runtime.c), [imu_monitor.c](../app_program/imu_monitor.c). | `test_imu_monitor`, `test_buddy4_runtime` (simulated sensor/kernel), `test_fixed_math`, `test_imu_numeric`; 107,100 physically consistent orientation fixtures with five vertical-field cases (updated 14 November 2026 for the corrected heading tilt compensation; earlier: 21,420 horizontal-field fixtures). One operator-reported IMU-only hardware check of the corrected image (14 November 2026): automatic calibration, zero read errors, level/tilted/level mean headings within about 2.1°; see [BUDDY4_IMPLEMENTATION.md](BUDDY4_IMPLEMENTATION.md). | Mounting axis, bias/scale/magnetic calibration, vibration and motor interference. Numerical fixture error is not physical sensor accuracy. Absolute heading accuracy is not physically verified; turn-rate noise remains observable. |
| Buddy 4 FR20â€“FR21: hump and motion events | Climb/descent/completed/incomplete/impact events; separate validity and age. Timestamped pitch plus encoder distance estimates current/last/max height; invalid or stale fusion invalidates height and incomplete events are bounded. [imu_monitor.c](../app_program/imu_monitor.c), [hump_height.c](../app_program/hump_height.c). Height source and validity are transmitted. | `test_hump_height`: slope geometry, signed/repeated/stopped travel, wrap, stale/invalid paths and completion validity; `test_buddy4_terrain`: synthetic entry/descent, time/travel gates, completions/cancellations, both roll directions, completed-only maximum and fault preservation; runtime/codec event tests. | Known physical humps, event thresholds, pitch/wheel-slip/time-alignment effects and highest-peak accuracy. Both geometric and retained acceleration-based estimates remain experimental. |
| Buddy 5 FR22â€“FR24: coarse/fine sensing and detection | Nonblocking echo capture/timeouts, 30/60/90/120/150-degree coarse pass, additional 10-degree profile rays and targeted 5-degree fine pass, median filtering, servo settling, stopped-only scans. [task_perception.c](../app_program/task_perception.c), [ultrasonic.c](../app_program/ultrasonic.c). | Packed profile and invalid-range model tests in `test_navigation_integration`; driver/source build checks. | **Acquisition enables at boot for operator-confirmed wiring.** No repeated USB confirmation. Software does not measure ECHO voltage. Real servo angles, echoes, detection rate and scan duration remain unmeasured. |
| Buddy 5 FR25: location, width, closest point and clearance | Thirteen-ray profile, closest return, angular region, conservative lateral projection and apparent acoustic chord. [obstacle_profile.c](../app_program/obstacle_profile.c). | Geometry/packed-ray fixtures and invalid/boundary cases in navigation integration test. | **Partial:** `width_valid` deliberately stays false. Acoustic chord is not calibrated physical obstacle width; clearance is a provisional estimate. Known-width/distance/angle trials and a defensible width method are still required. |
| Buddy 5 FR26â€“FR28: avoidance, unsafe stop and line reacquisition | Stop confirmation before scan, profile validity/freshness/clearance checks, side selection, encoder-based bypass sequence, forward-range monitoring and bounded IR recovery; failed/unknown conditions hold stopped. [navigation_logic.c](../app_program/navigation_logic.c). | Simulated stopâ†’scanâ†’bypassâ†’searchâ†’reacquisition; invalid range and motion timeout tests. | Course-specific detour geometry, lateral blind regions, obstacle lengths, collision-free clearance and physical line reacquisition. Fixed geometry/thresholds are provisional; simulation does not prove a safe real route. |

## Non-functional coverage

| Requirement / target | Implemented and software evidence | Remaining verification |
|---|---|---|
| NFR1â€“NFR3: independence, priority, C/ÂµT-Kernel | Networking has its own owner; autonomous tasks do not wait for broker/GUI. Safety 4, Motion 6, line/barcode 7, IMU 8, Navigation 9 and perception 10 precede telemetry 11/display 12/diagnostics 14. Telemetry runs on core 0; control/sensing on core 1. Active tasks and strict host syntax checks cover single/SMP configurations. | Measure real task releases, execution, lock hold time, priority effects and radio/IRQ load. Core assignment/build symbols do not prove live scheduling. |
| NFR4â€“NFR5: telemetry 200 ms, heartbeat 1 s | Default 200 ms telemetry (runtime range 100â€“10,000 ms), 1,000 ms heartbeat. Codec/command tests plus PC integration rate change. | Pico publication jitter/drop under representative broker/network load. |
| NFR6: begin retry within 5 s of detected loss | Wi-Fi retry backoff 5,000 ms; MQTT retry 2,000 ms; bounded connect/DNS attempts. `test_wifi_retry` and mocked network tests cover failure/backoff/wrap. | Detection latency and scheduler delay on actual Wi-Fi. A nominal 5,000 ms timer alone does not prove a strict wall-clock 5 s limit. |
| NFR7, NFR9â€“NFR10: liveness, malformed input, sequence | GUI offline after three absent 1 s heartbeats; disconnected broker means unknown. Retained/duplicate/old-session messages cannot make a robot live. Fixed-length/range/padding checks and bounded receive/queues; 16-bit sequence plus 32-bit boot session. | Real Pico long outages and radio/TCP fragmentation. PC and mocked parser checks passed; they do not demonstrate electrical/scheduler robustness. |
| NFR8: settings survive restart, no rebuild | `ROBOCFG1` atomically applies RAM profile; explicit `ROBOSAVE` writes dual CRC/generation flash slots only while disarmed/stopped with peer-core coordination. Boot reloads saved settings. PC profile JSON plus optional Windows-account DPAPI secret sidecar restores GUI configuration. | Actual USB apply/save ACK, power-cycle reload, interrupted flash write/recovery and MCU core parking. Host record corruption/torn-record tests validate record logic only. Public profiles exclude passwords; Pico flash settings are not encrypted at rest. |
| NFR11: Motion 20 ms / 50 Hz | Absolute-release loop, skipped-release accounting, independent regulation, host controller/timing fixtures. | Actual control jitter/WCET, wheel response and stopping under chassis load. |
| NFR12: line/barcode â‰¥50 Hz | Line task nominal 10 ms, three-sample stability filter; barcode edges captured asynchronously rather than spatially undersampled 20 ms polling. Bounded ring stress passed. | Full-load GPIO edge latency/maximum barcode speed. Investigate PIO if capture timing cannot meet the course dimensions/speed. |
| NFR13: IMU nominal 10 ms / 100 Hz | Absolute-release processing, acquisition/fault retry and overrun counters; runtime host tests. | Hardware acquisition + processing + scheduling time. Earlier supplied IMU logs show overruns; they do not verify the revised integrated image meets 10 ms. |
| NFR14 and NFR17: provisional Â±2 cm and â‰¥95% detection | Range bounds, invalid/no-echo separation, median filter and fail-safe logic exist. | No calibrated integrated accuracy/reliability trial set. Agree distance/material/angle range and acceptance conditions, then measure error and detection success. |
| NFR15: provisional five-angle coarse scan â‰¤2 s | Five-angle coarse phase with explicit settling, repeated pings and bounded attempts. | **Unmeasured and not guaranteed:** servo travel, three valid pings per ray and retries may exceed 2 s. Time the coarse phase on hardware and revise acquisition/timing or agree the target before claiming compliance. |
| NFR16: decision â‰¤500 ms after fine scan | Profile published immediately after targeted fine acquisition; Navigation consumes it at nominal 20 ms. No further acquisition is inserted before publication. | End-to-end measured fine-completionâ†’profileâ†’navigation-decision deadline under full load. |

## Change Requirement 1 evidence

| Required evidence | Available software evidence | Limit |
|---|---|---|
| Field ranges, precision and minimum bits | [MINIMUM_BITS.md](MINIMUM_BITS.md), [MQTT_PROTOCOL.md](MQTT_PROTOCOL.md), shared wire field definition; packed application/scan/barcode fields and bounded integer arithmetic. Five faults use five meaningful bits with subsystem-owned updates. | Atomic/kernel/hardware containers and ABI padding still occupy addressable storage; meaningful bits must not be confused with allocated bytes. Full-range counters/timestamps retain their declared range. |
| Safe shared packed data | Task mutexes for RobotState/IMU snapshots; atomic coherent encoder/IRQ exchange; bounded barcode ring; owner-only networking and copy-out snapshots. Host multi-thread stress and concurrent bridge tests pass. | Host mutex/atomic models do not measure RP2040 memory ordering, ISR latency or integrated lock timing. Disabling local interrupts alone would not protect SMP-shared fields. |
| Message size and correctness | Current full telemetry: **1022 bits / 128 bytes**; heartbeat: **84 bits / 11 bytes**; diagnostic commands one/two bytes. C/Python golden vectors, 1,000 full round trips, all 65,536 two-byte command words, malformed/range/padding cases; no raw PWM in full telemetry. | Historical 26-byte/8-byte messages describe less information and cannot be used as a like-for-like full-system compression ratio. MQTT/TCP/topic headers and fixed buffer allocation are separate costs. |
| RAM comparison | Representation/layout reports and ARM ELF/link-map evidence are documented separately; manifest records static main RAM and reserved configuration flash. | Added subsystem integration changes the workload. Do not equate a smaller struct or payload with whole-system RAM savings; distinguish comparable baseline measurements from estimates. Runtime heap use, task/interrupt stack high-water and exhaustion margin still require hardware measurements. |
| Correctness/performance | Strict host compile/syntax checks, 34 native + six Python program runs, concurrency models, binary interoperability and 13 local broker/GUI checks. | Full MCU timing, physical numeric accuracy and course functionality remain unverified. CR1's required no-unacceptable-performance-degradation demonstration is not complete until hardware measurements exist. |

The user-requested [MQTT manual controls](MQTT_MANUAL_TEST.md) are an optional
bench profile, outside FR8's assessment scope. Default assessment firmware still
rejects driving commands; separate handler-presence evidence and five additional
PC broker/control checks are recorded. Manual driving has not been tested on
the physical robot. The host total above includes both assessment and bench
command/gate tests.

## Conditions before the integrated robot demonstration

The source pin map resolves the old GP16 IR/sonar collision: line GP2/GP6,
barcode GP7, sonar TRIG/ECHO GP16/GP17, servo GP12, encoders GP26/GP27 and GP0/GP1,
IMU I2C0 GP4/GP5, OLED I2C1 GP14/GP15 and motors GP8â€“GP11. GP18 belongs to the
onboard NeoPixel. **This is the intended map, not a continuity-test result.**
The operator has confirmed the assembled ultrasonic hardware and requested
removal of repeated confirmation. Acquisition enables at boot; the GUI has no
hardware-confirmation checkbox. Software does not verify ECHO voltage or cable
continuity. Local USB `ROBOSONAR 0/1` remains an optional session disable/enable,
with the configured enabled default restored on restart.

Boot remains disarmed. GP20 requests local start only after calibrated/fresh
sensor and motion readiness checks; GP21 requests local stop. Assessment MQTT cannot arm or
drive the robot; the separate bench image permits supervised local-enabled manual testing. Save network settings while disarmed, then physically verify
restart persistence. A saved home profile can be replaced over USB for school or
the professor's broker without a firmware rebuild.

Record calibration and integrated trials for motor polarity/encoder scales/PID,
line/barcodes/junction geometry, IMU orientation/known humps, sonar accuracy and
width/clearance, real scan/control/ISR timing, supply stability and heap/stack
margin. Historical Buddy 5 isolated bench observations (including apparent widths
far exceeding the test objects) justify keeping physical width invalid; they do
not verify this full-system image. The user still needs to flash manually and
perform these measurements before assessment readiness can be claimed.


### 28 October GUI/sensor-debug integration

The top-down view, conservative projected-depth acoustic span, bounded binary
sensor diagnostics and always-visible manual bench panel are documented in
[SENSOR_DEBUG_AND_VISUALIZATION.md](SENSOR_DEBUG_AND_VISUALIZATION.md). IMU
rejection/filter/timing/freshness fixes and remaining magnetic data-ready limits
are in [IMU_REVIEW_20261028.md](IMU_REVIEW_20261028.md). Assessment FR8 remains
unchanged; the manual bench profile is distinct. Diagnostic publications have
bounded optional admission and do not become a navigation/liveness input.
The software evidence is34 native programs, six Python programs including49
GUI units, and30 isolated real-broker checks across the three integration suites.
Physical servo rotation, echo voltage, width/heading/height accuracy, PID and
full course/timing verification remain outstanding.
