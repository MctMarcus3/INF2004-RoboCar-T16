> **Current integrated implementation:** autonomous coarse/fine acquisition and Stage 3 location/width profiling are now in the normal perception task. See [the active Stage 3 guide](docs/STAGE3_OBSTACLE_PROFILING.md). Historical experimental handoff notes follow and are preserved below.

# Buddy 5 — Spatial Optimizer

**INF2004 RoboCar — Team 16**  
**Subsystem:** Ultrasonic Sensing, Servo Scanning, Obstacle Profiling and Avoidance Support  
**Development branch:** `bettina`  
**Status:** Individual hardware testing completed; physical-width estimation and integration pending  
**Last updated:** 26 October 2026

---

## 1. Overview

Buddy 5 is responsible for detecting obstacles using the HC-SR04 ultrasonic sensor and servo, analysing their position and approximate dimensions, and providing information to support safe obstacle avoidance.

The intended workflow is:

1. Detect obstacles using ultrasonic measurements.
2. Perform a coarse scan to identify nearby returns.
3. Perform a finer scan around the nearest return.
4. Analyse a full scan to estimate obstacle location and width.
5. Evaluate possible left/right clearance.
6. Support an appropriate avoidance manoeuvre.
7. Coordinate with line-following and motion control to reacquire the line.

**Current progress:** Stages 1–3 have experimental implementations. Obstacle detection and scanning have been hardware-tested. Accurate physical-width estimation, clearance validation, avoidance movement and line recovery are not complete.

## 2. Relevant Project Files

| File | Purpose |
|---|---|
| `app_program/app_main.c` | Contains the isolated Buddy 5 test, scanning, profiling and calibration output |
| `app_program/ultrasonic.c` | HC-SR04 trigger, echo measurement and distance calculation |
| `app_program/ultrasonic.h` | Ultrasonic function declarations and pin checks |
| `app_program/servo.c` | Servo PWM initialization and angle control |
| `app_program/servo.h` | Servo function declarations and GP12 assignment |
| `config/robot_hardware.h` | Hardware pins, feature flags and isolated-test configuration |
| `app_program/task_perception.c` | Existing team perception task; future Buddy 5 integration point |
| `app_program/robot_state.h` | Shared robot state, including distance and obstacle detection fields |

Most of the experimental Buddy 5 logic currently resides in `app_main.c` under `#if ROBOT_BUDDY5_ULTRASONIC_TEST`.

The experimental scanning and profiling implementation is not yet fully integrated into the normal perception task.

## 3. Hardware Configuration

| Component | Pin / configuration |
|---|---|
| Microcontroller | Raspberry Pi Pico W on Cytron Robo Pico |
| Ultrasonic sensor | HC-SR04 |
| Ultrasonic TRIG | GP16 in the tested configuration |
| Ultrasonic ECHO | GP17 |
| Servo PWM | GP12 |
| Servo calibration | −10° software offset |
| Ultrasonic measurement range in code | Valid values 1–400 cm |

### Important hardware issues

**GPIO conflict:** The available project configuration also assigns GP16 to the right IR line sensor. The isolated Buddy 5 test uses GP16 as ultrasonic TRIG, but this is not a safe final integration configuration.

Before enabling both subsystems, the team must agree on the final physical wiring and update the corresponding pin definitions. The existing repository documentation proposes moving ultrasonic TRIG to GP18, but that rewiring has not been confirmed by Buddy 5 hardware testing.

**Echo voltage:** Confirm that the HC-SR04 ECHO signal is limited to a Pico-safe 3.3 V logic level. A 5 V ECHO signal must not be connected directly to an RP2040 GPIO.

Do not assume the isolated wiring is suitable for integrated operation.

## 4. Implemented Features

### 4.1 Servo calibration

The servo has been physically tested.

The following offset was used to align the intended forward direction:

`B5_SERVO_OFFSET_DEG = -10`

For example:

| Intended angle | Servo command |
|---|---|
| 30° | 20° |
| 60° | 50° |
| 90° | 80° |
| 120° | 110° |
| 150° | 140° |

The ultrasonic sensor was observed rotating correctly through the intended scanning range.

### 4.2 Coarse scanning

A five-angle scan is implemented:

**30°, 60°, 90°, 120°, 150°**

The code obtains median-filtered distances and selects the smallest valid measurement.

When multiple angles have the same minimum distance, the selection algorithm prefers the angle closest to the specified reference direction.

### 4.3 Fine scanning

After the coarse scan, the servo scans five angles at 10° intervals around the selected direction, within the configured 30°–150° limits.

This provides additional measurements around a candidate obstacle.

### 4.4 Median filtering

For each scan angle:

- Collect three valid ultrasonic readings.
- Allow a maximum of five attempts.
- Use the median of the three valid readings.
- Store zero if fewer than three valid readings are obtained.

Median filtering improves resistance to individual outliers but does not guarantee that every reported distance represents the intended obstacle.

### 4.5 Compact distance storage

Distances are stored using 9 bits per reading:

- `0`: invalid
- `1–400`: valid distance in centimetres

Current packed storage requirements:

| Scan | Readings | Storage |
|---|---:|---:|
| Coarse | 5 | 6 bytes |
| Fine | 5 | 6 bytes |
| Full profile | 13 | 15 bytes |

This storage is local to the Buddy 5 test implementation. It is not the final agreed MQTT payload format.

### 4.6 Full obstacle profiling

The full profile scans from **30° to 150° in 10° increments**, giving 13 measurements.

The current profiling algorithm reports:

- Closest measured distance and direction.
- Near-minimum angular region.
- Directional uncertainty.
- Continuous near-return region.
- Consecutive-angle confirmation.
- Candidate distance transitions.
- Whether the region reaches a scan boundary.
- Stability compared with the previous scan.
- Numerical apparent projected width.
- Conservative angular avoidance region.

The current region-detection thresholds are experimental and have not been validated for physical-width accuracy.

### 4.7 Boundary and stability checks

The implementation identifies when an apparent region:

- Touches the minimum or maximum scan angle.
- Has a candidate distance transition on either side.
- Remains approximately consistent between consecutive scans.

A repeatable region means that the measurements are similar between scans. It does **not** prove that the physical edges of an obstacle have been measured.

### 4.8 Calibration CSV output

Every completed full profile produces a `[B5CSV]` line.

Format:

`scan,d30,d40,d50,d60,d70,d80,d90,d100,d110,d120,d130,d140,d150,min_cm,min_angle`

Example:

`[B5CSV] 12,72,30,30,30,29,29,29,29,30,29,31,31,187,29,90`

Here, the 13 distance values correspond to angles 30° through 150°. A value of zero means an invalid reading.

This output supports repeatable experiments without copying the entire serial log.

## 5. Hardware Tests and Findings

Tests were conducted using a box with two different sides:

- 19 cm wide face.
- 7 cm wide face.

The box was placed at different distances and directions to examine the behaviour of the sensor.

### 5.1 Centred obstacle comparison

| Measurement | 19 cm face | 7 cm face |
|---|---|---|
| Actual obstacle width | 19 cm | 7 cm |
| Measured distance | 29 cm | 28 cm |
| Obstacle direction | 90° | 90° |
| Observed angular region | 40°–140° | 30°–140° |
| Apparent projected width | 69 cm | 82 cm |
| Repeated scans | 3 | 3 |
| Region stability | Repeatable | Repeatable |

The 19 cm trials correspond to calibration scans 10–12. The 7 cm trials correspond to scans 22–24.

### 5.2 Main observations

**Distance measurement:** The ultrasonic sensor consistently measured the nearest surface at approximately the expected distance.

**Coarse and fine scanning:** Both scans ran successfully and produced usable measurements.

**Obstacle direction:** Moving the box toward the 30° or 60° side changed the nearest-return directions. However, the exact minimum angle is not necessarily the object's true centre.

**Median filtering:** Three-sample median filtering reduced the influence of individual inconsistent readings.

**Physical-width estimation:** The existing geometric calculation substantially overestimated the real width. In particular, the narrower 7 cm face produced a larger apparent angular region than the 19 cm face.

This indicates that the current ultrasonic return region cannot be treated as the object's physical width.

Possible contributing factors include the broad acoustic response, reflected echoes, obstacle orientation and nearby surfaces. These have not been fully isolated experimentally.

**Conclusion:** A single stationary servo scan has not yet demonstrated reliable physical-width estimation.

## 6. Current Limitations

| Area | Current limitation |
|---|---|
| Physical width | Numerical apparent width is available, but accurate physical-width estimation is not achieved |
| Obstacle boundaries | Acoustic transitions may not represent real physical edges |
| Direction | Exact minimum direction can be ambiguous across broad regions |
| Left/right clearance | No validated usable-clearance estimate yet |
| Avoidance | No Buddy 5-controlled bypass movement implemented |
| Line reacquisition | Pending coordination and integration |
| Invalid readings | No echo or insufficient valid samples must not be treated as clear space |
| Timing | Scan duration, latency and interaction with other RTOS tasks are not yet validated |
| MQTT | Buddy 5 experimental profiling data is not yet published through the team's MQTT pipeline |
| Hardware | Final ultrasonic/IR GPIO conflict and ECHO voltage protection need confirmation |

### Detection and stopping thresholds

The isolated test currently uses a 20 cm near-return threshold and a 60 cm profiling range.

These values are experimental. The 20 cm threshold is not a validated emergency stopping distance and should not prevent earlier obstacle profiling.

A final system should distinguish obstacle-detection distance, stopping distance and the distance required for safe avoidance.

### Width-estimation accuracy

The professor clarified that the expected obstacle width is approximately **10–20 cm** and that the system should estimate and report the width.

Width-estimation accuracy will be considered during evaluation.

The current implementation is not yet able to satisfy this requirement reliably. No calibrated accuracy claim should be made using the present apparent-width formula.

## 7. Isolated Test Configuration

In `config/robot_hardware.h`, the current isolated-test flag is:

`#define ROBOT_BUDDY5_ULTRASONIC_TEST 1`

When enabled, this selects the Buddy 5 test branch of `app_main.c`.

The isolated test:

- Initializes the motors and commands them to stop.
- Initializes the ultrasonic sensor and servo.
- Repeatedly performs coarse, fine and full-profile scans.
- Prints results over USB serial.
- Does not start the normal group application tasks.

**Important for teammates:** Setting `ROBOT_BUDDY5_ULTRASONIC_TEST` to `0` restores the normal application startup branch. It does not automatically enable integrated ultrasonic scanning.

The separate `ROBOT_ULTRASONIC_ENABLED` flag is currently `0` in the inspected configuration. The isolated test initializes the ultrasonic driver directly, so that flag alone must not be relied upon to resolve the physical pin conflict.

Before normal team testing, review the configuration flags, hardware wiring and motor behaviour with the relevant subsystem owners.

## 8. Building and Running the Test

Development environment used:

- Windows PowerShell and VS Code.
- WSL Ubuntu.
- GNU Make and ARM cross-compiler.
- Raspberry Pi Pico SDK.

From Ubuntu, navigate to the repository:

`cd "/mnt/c/Users/betti/Desktop/INF2004 Project/INF2004-RoboCar-T16"`

Build the isolated offline test:

`make -C build_make -j8 SMP=1 CONSOLE=usb_cdc WIFI=none PICO_SDK_PATH="$HOME/pico/pico-sdk"`

UF2 file used for testing:

`build_make/mtk3pico_smp1_usb_cdc.uf2`

Flash the UF2 to the Pico W using BOOTSEL mode. During isolated tests, keep the robot stationary with its wheels raised.

### Viewing serial output

From Windows PowerShell, identify the COM port:

`[System.IO.Ports.SerialPort]::GetPortNames()`

Use a serial monitor at 115200 baud. The port used during previous testing was COM3, but this may change.

Relevant serial output headings:

- `[B5] === COARSE SCAN ===`
- `[B5] === FINE SCAN ===`
- `[B5] === FULL PROFILE SCAN ===`
- `[B5] === OBSTACLE PROFILE ===`
- `[B5CSV]`

The isolated test-local fault bit `0x01` indicates that one or more ultrasonic attempts did not produce a valid measurement during that test cycle. It is not the final team-wide fault-bit mapping.

## 9. Information for Other Buddies

### Buddy 1 — MQTT / Telemetry

Buddy 5 currently collects and displays scanning data through serial output.

The experimental profile is not yet integrated into MQTT telemetry.

The team state already includes `front_distance_cm` and `obstacle_detected`, but these do not provide the complete experimental obstacle profile.

Before integration, agree on:

- Which Buddy 5 values should be published.
- Compact binary encoding and field sizes.
- Validity and fault representation.
- Whether to transmit the entire profile or only selected measurements.
- How stale and invalid readings should be represented.
- Safe ownership and synchronization of shared state.

Buddy 1 should review the isolated-test flag before testing normal MQTT task startup.

### Motion / Navigation Buddy

The profiling experiment currently does not issue movement commands.

Future integration will need an interface for:

- Requesting and confirming a safe stop.
- Obtaining robot position or encoder displacement.
- Performing controlled avoidance movement.
- Confirming completion or failure of a movement.
- Requesting line recovery.

The actual owner of each transition and command must be agreed upon before integration.

### Safety and Shared State

An invalid or stale ultrasonic reading is **UNKNOWN**, not a clear path.

Scanning while stationary should be coordinated with motor-stop confirmation.

The safety owner and priority of stop requests must be agreed upon before executing automatic avoidance.

The isolated test should not be treated as evidence that the complete robot is safe to operate autonomously.

## 10. Next Steps When Buddy 5 Resumes

### Priority 1 — Review the team's latest implementation

Before continuing development:

- Pull the latest changes after reviewing and preserving the local branch.
- Check changes to motor control, encoders, perception, line following, telemetry and shared state.
- Confirm the actual hardware wiring, including ultrasonic TRIG/ECHO and right IR.
- Confirm whether a safe stop-confirmation mechanism is available.
- Check for relevant integration changes before moving Buddy 5 logic out of isolated test mode.

### Priority 2 — Improve physical-width estimation

Do not assume the current apparent angular span equals physical width.

Investigate whether different obstacle widths produce distinguishable measurements using controlled test distances and orientations.

If stationary scanning remains insufficient, investigate multi-position sensing using known robot displacement. This requires coordination with the motor/encoder owner.

Any calibrated model should be validated using separate measurements and assessed against actual obstacle widths.

### Priority 3 — Integrate obstacle profiling

Refactor the working scanning and profiling logic into an appropriate Buddy 5 module or RTOS task rather than relying on the isolated `usermain()` test.

Maintain safe shared-state updates and avoid long blocking operations in high-priority tasks.

### Priority 4 — Integrate avoidance support

Once reliable obstacle information and motion interfaces are available:

- Evaluate candidate left/right clearance.
- Include robot width and safety margins.
- Choose an appropriate movement or safe hold.
- Coordinate movement execution with the motion subsystem.
- Verify obstacle clearance and line reacquisition.

### Priority 5 — Validate system behaviour

Recommended tests include:

- Detection at different distances.
- Detection of 10–20 cm obstacles.
- Obstacle positions on the left, centre and right.
- Repeated scan stability.
- Invalid echo and timeout behaviour.
- Scan duration and RTOS responsiveness.
- Motor stopping latency.
- Successful obstacle bypass.
- Successful line reacquisition.

Record actual measurements, test conditions and supporting evidence before claiming timing or accuracy requirements have been satisfied.

## 11. Current Handover Status

**Completed / demonstrated individually**

- Ultrasonic sensor readings.
- Servo calibration and scanning.
- Coarse scanning.
- Fine scanning.
- Three-sample median filtering.
- Compact 9-bit distance storage.
- Experimental obstacle profiling.
- Candidate boundary and repeated-scan checks.
- Calibration CSV output.

**Pending**

- Reliable physical-width estimation.
- Validated left/right clearance.
- Automatic avoidance movement.
- Line reacquisition integration.
- MQTT publication of Buddy 5 profile data.
- Final pin and electrical configuration.
- End-to-end timing, safety and integration tests.

**Handover note:** Buddy 5 development is temporarily paused while the robot is passed to Buddy 1 for MQTT and other subsystem work. Existing hardware-test results and limitations are documented here so that Buddy 5 can resume from the current implementation without repeating the same initial experiments.

---

**Summary:** Buddy 5's individual ultrasonic and servo scanning is functional in hardware tests. The remaining major challenge is reliable physical-width estimation and integration with the team's motion, safety, line-following and telemetry capabilities.