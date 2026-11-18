> **Historical guide (2026-10-23):** superseded for the current robot by [INTEGRATED_SYSTEM.md](docs/INTEGRATED_SYSTEM.md). Older mode, TRIG GP18, remote-control and protocol instructions below must not be used for the full-system image. The current map uses TRIG GP16, local start/stop and diagnostic-only MQTT.

# RoboCar changes, modes, build and test guide

This guide describes the application configuration checked on 2026-10-23.
The current mode is the **offline wheel-speed test**. Source settings take effect
only after rebuilding and flashing the new UF2.

## 1. What changed

| Area | Current implementation | Where to look |
|---|---|---|
| PID | Separate full PID controller with elapsed-time calculation, integral limits, anti-windup and reset handling. Wheel defaults use PI because Kd is zero. | [PID.c](app_program/PID.c), [PID.h](app_program/PID.h) |
| Wheel feedback | Independent left/right encoder speed measurements in cm/s feed two wheel controllers. Their outputs command PWM. | [motion_feedback.c](app_program/motion_feedback.c), [task_motion.c](app_program/task_motion.c) |
| Motor output | Signed PWM percentage selects direction and duty. Automatic wheel control currently rounds to whole-percent PWM. | [motor.c](app_program/motor.c) |
| Encoder capture | Both edges of A/B are decoded; legal transitions update wrapping counts, invalid transitions update diagnostic totals. | [encoder.c](app_program/encoder.c), [encoder_rp2040.c](app_program/encoder_rp2040.c) |
| Encoder tolerance | Allows occasional invalid transitions, but rejects bursts or sustained errors. Stall protection remains enabled. | [robot_hardware.h](config/robot_hardware.h), [motion_feedback.c](app_program/motion_feedback.c) |
| Offline testing | Automatic readiness check, start delay, timed run and latched stop; wheel-only and line-follow modes. | [offline_test.c](app_program/offline_test.c), [app_main.c](app_program/app_main.c) |
| OLED diagnostics | Offline status, countdown, restart reason, PWM, encoder counts and measured speed; wheel test also shows targets and BAD totals. | [task_display.c](app_program/task_display.c) |
| Minimum-bit data | Bounded fields, shared fault bits, compact binary messages and integer/fixed-point application calculations, including IMU maths. | [Minimum-bit audit](docs/MINIMUM_BITS.md) |
| MQTT/dashboard | Binary application commands and telemetry; the Python codec decodes the firmware representation. | [robot_protocol.py](robot_protocol.py), [dashboard.py](dashboard.py) |
| Timing/network recovery | Hardware timer initialization supports offline timing; Wi-Fi retry logic handles association/DHCP timeouts. | [Encoder and speed details](docs/ENCODERS_AND_SPEED.md) |

The original timed straight/turn/U-turn switch cases still use PWM commands.
They are not encoder distance/angle controllers. The wheel PID feedback path is
used during `ACT_LINE_FOLLOW`, including the wheel-speed bench test.

Finer 0.1% PWM and distance-based straight-line correction were discussed but
are **not implemented**. This guide does not change firmware settings.

## 2. Wiring and current settings

These are **GPIO numbers**, not Pico physical header pin numbers.

| Wheel | Motor outputs | Encoder A | Encoder B |
|---|---|---|---|
| Left | GP10 / GP11 (M2) | GP0 (header pin 1) | GP1 (header pin 2) |
| Right | GP8 / GP9 (M1) | GP26 (header pin 31) | GP27 (header pin 32) |

Encoder connector: 1 = GND, 2 = A, 3 = B, 4 = encoder supply,
5/6 = motor connections. The supplied wiring diagram shows 3.3 V for the encoder
supply; verify the actual module rating. Use a common ground. Power off before
changing wiring. GP0/GP1 are used by encoders, so use the USB console, not UART0.

Current values in [config/robot_hardware.h](config/robot_hardware.h):

| Setting | Value |
|---|---:|
| `ROBOT_ENCODERS_ENABLED` | `1` |
| `ROBOT_ENCODER_LEFT_COUNTS_PER_METRE` | `10300U` |
| `ROBOT_ENCODER_RIGHT_COUNTS_PER_METRE` | `9397U` |
| Both encoder polarity settings | `1` |
| `ROBOT_OFFLINE_START_DELAY_MS` | `5000U` |
| `ROBOT_OFFLINE_RUN_MS` | `10000U` |
| `ROBOT_ENCODER_BAD_TRANSITIONS_PER_SAMPLE` | `2U` |
| `ROBOT_ENCODER_BAD_SAMPLE_LIMIT` | `3U` |
| `ROBOT_ULTRASONIC_ENABLED` | `0` |

Calibration values are specific to your measurements; repeat calibration to
verify them. Ultrasonic detection is disabled because the original TRIG pin
conflicted with the right line sensor. The configured replacement is GP18,
with ECHO on GP17; only enable it after the wiring is corrected.

In [app_program/robot_state.c](app_program/robot_state.c):

```c
g_state.base_speed_dcms = 150; /* 15.0 cm/s */
g_state.left_kp_gain = g_state.right_kp_gain = 1000; /* 1.000 */
g_state.left_ki_gain = g_state.right_ki_gain = 2000; /* 2.000 */
g_state.left_kd_gain = g_state.right_kd_gain = 0;    /* 0.000 */
```

Speed settings use 0.1 cm/s units; PID gains use 0.001 units. The separate
`kp_gain`, `ki_gain`, `kd_gain` fields tune line steering, not wheel speed.
See the [minimum-bit audit](docs/MINIMUM_BITS.md) before changing valid ranges:
wheel speeds use 11 meaningful bits, signed whole-percent PWM uses 8, and each
gain uses 16. Hardware register accesses and atomic containers retain their
required widths; small fields do not imply every C object occupies that few bits.

## 3. Enable or disable offline testing

Edit the existing definitions inside the `#ifndef` blocks in
[config/robot_hardware.h](config/robot_hardware.h). Do not add duplicate definitions.

| Desired mode | `ROBOT_OFFLINE_TEST` | `ROBOT_WHEEL_SPEED_TEST` | Build profile |
|---|---:|---:|---|
| Test PID, PWM and encoders without Wi-Fi | `1` | `1` | Offline |
| Test line following without Wi-Fi | `1` | `0` | Offline |
| Dashboard/MQTT operation | `0` | `0` | Wi-Fi |

Currently `ROBOT_WHEEL_SPEED_TEST` is defined as `ROBOT_OFFLINE_TEST`, so it
automatically follows the offline flag. You can replace that value with the
explicit `0` or `1` shown above. `OFFLINE=0` with `WHEEL_SPEED_TEST=1` is invalid.
These are C header settings, not ordinary `make` command-line switches.

### Offline wheel-speed mode

- No Wi-Fi, dashboard, line detection or IMU calibration is needed.
- Valid calibrated encoder feedback starts a 5-second countdown.
- Both targets become 15.0 cm/s for up to 10 seconds, then PWM becomes zero.
- Invalid feedback or a stall ends the test early. Reset starts a new test.
- IMU and perception tasks are not started; obstacle detection is unavailable.
- The dashboard cannot stop this offline mode. Keep motor power accessible and
  lift the drive wheels for the first run.

### Offline line-follow mode

- Encoder readiness and startup IMU calibration are required. Keep the car still
  during IMU calibration.
- After the readiness delay, line sensors and barcode mappings control motion.
- The timed run still ends after 10 seconds or an earlier stop condition.
- Ultrasonic detection remains disabled with the current configuration.

### Online mode

The offline auto-start sequence is disabled. Motion requires Wi-Fi and MQTT
connections, IMU readiness, calibrated valid encoders, an armed/manual command,
and no blocking obstacle or stall condition. Use the dashboard after telemetry
starts arriving. Merely connecting the PC dashboard to a broker does not prove
the Pico is connected.

## 4. Build the UF2 in WSL

Run these commands in **WSL/Linux**, from the project root:

```bash
cd /mnt/c/Users/ASUS/OneDrive/Desktop/build/motion_control
```

The build needs GNU make, host GCC/G++, `arm-none-eabi-gcc`, Python 3 for tests,
and the Pico SDK with TinyUSB. Wi-Fi also needs the CYW43 and lwIP submodules.
See [toolchain and SDK setup](docs/GETTING_STARTED.md). For this robot, keep
`CONSOLE=usb_cdc` because the encoders occupy the UART pins.

The commands below expect the SDK at `motion_control/sdk/pico-sdk`.
`PICO_SDK_PATH=../sdk/pico-sdk` is relative to **build_make**, where make runs.
If the SDK is elsewhere, pass its absolute Linux path instead.

### Offline build (either offline mode)

```bash
make -C build_make -j8 SMP=1 CONSOLE=usb_cdc WIFI=none \
  PICO_SDK_PATH=../sdk/pico-sdk
```

Flash: **`build_make/mtk3pico_smp1_usb_cdc.uf2`**.

### Online build

First set both test flags to `0`. Configure local headers as needed:

| Local file | Template / required setup |
|---|---|
| `config/wifi_credentials.h` | Copy the `.example.h` if missing; set SSID, password, authentication and credentials-ready flag. |
| `config/mqtt_broker.h` | Copy its example if missing; set `ROBOT_MQTT_BROKER_SET=1` and the broker PC's LAN address/port. |
| `config/udp_test_config.h` | Copy its example if missing and set the echo-server address required by the UDP build option. |
| `config/tcp_test_config.h` | Copy its example if missing and set the echo-server address required by the TCP build option. |

Preserve existing local configuration files. The Pico's broker address must be
the broker computer's LAN address, not `localhost` or `127.0.0.1`. Keep credentials
in the ignored local headers; do not add them to this guide or commit them.

```bash
make -C build_make -j8 SMP=1 CONSOLE=usb_cdc WIFI=cyw43 \
  WIFI_JOIN=1 WIFI_NETIF=1 WIFI_DHCP=1 WIFI_DNS=1 WIFI_UDP=1 WIFI_TCP=1 \
  PICO_SDK_PATH=../sdk/pico-sdk
```

Flash: **`build_make/mtk3pico_smp1_usb_cdc_wifi_tcp.uf2`**.

### Common build messages

| Message | What to do |
|---|---|
| `cd: build_make: No such file or directory` | You may already be inside it. Return to the project root and use the commands above. |
| `TinyUSB not found` | Correct the SDK path and initialize its TinyUSB submodule; do not switch this robot to UART as a workaround. |
| Missing local config header | Copy the matching example only if the local file is missing, then configure it. |
| `Nothing to be done for 'all'` | Make considers that profile up to date. Confirm you saved the intended source/header and are building the correct checkout. Flashing is still a separate step. |

If using the SDK location above, missing submodules can be initialized from the
project root with:

```bash
git -C sdk/pico-sdk submodule update --init lib/tinyusb lib/cyw43-driver lib/lwip
```

The named files `robocar_speed_pid_test.uf2` and
`robocar_speed_pid_tolerant.uf2` are manual copies from previous builds. **Make
does not automatically refresh them.** Use the generated filename listed above.

## 5. Flash the Pico

1. Switch off motor power and lift the drive wheels before the first test.
2. Hold BOOTSEL while connecting the Pico's USB data cable to the PC.
3. Release BOOTSEL when the `RPI-RP2` drive appears.
4. Copy the UF2 for your selected mode onto that drive using Windows Explorer.
5. The Pico reboots. Check the OLED shows the expected mode before enabling
   motor power. Offline firmware can start automatically after readiness/delay;
   keep wheels clear and reset when ready for a complete test.

Building alone does not update the Pico. Changing modes always requires a new
build and flash; an older UF2 does not contain later calibration or gain changes.

## 6. Run software checks

From the project root in WSL:

```bash
make -C tests test -j8
```

This runs host tests and syntax checks for PID, encoder decoding, feedback/stall
handling, offline phases, Wi-Fi retry, fixed-point IMU calculations, shared state,
binary protocols and dashboard decoding. It also runs the minimum-bit source
check. All commands should exit successfully. For just that source check:

```bash
python3 tools/check_minimum_bits.py
```

These checks do not verify wiring, motor power, actual travel, timer frequency or
physical PID tuning. Build the ARM firmware separately using section 4.

## 7. Test PID, PWM and encoder feedback on the robot

1. Select offline wheel-speed mode, build and flash.
2. With wheels lifted and motor power ready, reset. Expect `SPEED:` status to
   progress through readiness, `START DELAY`, `RUNNING`, then `TEST DONE`.
3. Check both wheels turn in the intended forward direction. Stop power before
   correcting wiring. Encoder polarity changes correct count direction, not
   motor direction.
4. During running, read the OLED fields separately:

   | Field | Meaning / expected observation |
   |---|---|
   | `TGT` | Requested speed, normally 15.0 / 15.0 cm/s. |
   | `PWM L/R` | Signed duty percentage. Different left/right PWM is normal. |
   | `ENC` | Raw cumulative counts; should change while wheels rotate. |
   | `BAD L/R` | Cumulative invalid A/B transitions; track whether these increase. |
   | Bottom `cm/s` | Measured speeds; compare these with TGT to judge regulation. |
   | `D`, `U`, `R` | Remaining delay, uptime modulo 1000 seconds, countdown restart count. |

5. At the end, verify both motors stop and PWM reads zero. For the next run,
   reset only after preparing the robot again.
6. After the lifted-wheel check, repeat on a clear floor. Record readings at
   about 2, 5 and 8 seconds into each run; repeat three runs with similar battery
   and floor conditions. Record left/right speed, PWM, BAD and direction of drift.

The latest reported speeds (left 14.3-14.5, right 14.4-14.8 cm/s) are slightly
below the 15 cm/s target. PWM around 18-20 means percent duty, not 18-20 cm/s.
An unchanged `BAD R:1` alone does not repeatedly invalidate feedback.

If `START DELAY` keeps restarting, check `R` and the retained reason. If stopped
for encoder data, inspect A/B wiring and changing BAD totals. Current tolerance
rejects three or more new bad transitions in one sample, or three consecutive
affected samples on the same wheel. Clean samples reset that wheel's streak.

Stall protection during the automatic speed-control path triggers when a wheel
has at least 30% duty, at least 5 cm/s target, and at most 0.2 cm/s measured speed
for one second. Check power, mechanical resistance and feedback before changing
thresholds. Missing encoder pulses can look like a stopped motor.

Raw encoder totals wrap at 2^32. A backward step from zero can display
`4294967295`; that is a wrapping count, not billions of physical wheel turns.

## 8. Recheck calibration, then tune

1. After `TEST DONE`, confirm PWM is zero and disable motor power while keeping
   the Pico powered. Do not reset during the measurement.
2. Record both starting encoder counts.
3. Roll the car straight forward exactly 200 cm with both wheels touching the
   floor, without slipping. Record both ending counts.
4. Run the following in WSL, replacing the four uppercase placeholders with
   your recorded numbers:

   ```bash
   python3 tools/calibrate_encoders.py \
     --left-start LEFT_START --left-end LEFT_END \
     --right-start RIGHT_START --right-end RIGHT_END --distance-cm 200
   ```

5. Repeat three trials. Check consistency, then average each wheel's resulting
   counts/metre separately and round to an integer. Update the two calibration
   macros in `config/robot_hardware.h`; the script only prints results.
6. If forward motion gives a negative signed delta, check the script's polarity
   hint. Rebuild and flash after updating calibration/polarity.
7. Repeat the powered baseline before changing gains. If one wheel remains
   steadily below target without oscillation, a small Ki increase can be a
   controlled next trial. Change one wheel/one gain at a time. For example, a
   trial Ki of 2.200 is stored as `2200`; it is not a validated new default.
8. Compare settling, overshoot and drift across the same three runs. Revert a
   trial that causes surging or worsens response. Keep Kd at zero initially.

Equal measured wheel speeds do not guarantee a straight path if calibration,
effective wheel circumference, grip or mechanical alignment differs. Validate
travel before compensating with permanent unequal targets. Speed PI does not
directly correct accumulated heading or distance error.

## 9. Check the dashboard in online mode

1. Select online mode, configure the local network headers, build the Wi-Fi UF2
   and flash it.
2. Start the configured MQTT broker on your PC. It must accept connections from
   the Pico over the LAN on the configured port (normally 1883).
3. Keep `dashboard.py` and `robot_protocol.py` together in the project root.
   In **Windows PowerShell**, run:

   ```powershell
   python -m pip install paho-mqtt windows-curses
   python .\dashboard.py
   ```

4. The dashboard defaults to `localhost:1883`, appropriate when the broker is on
   the same Windows PC. If it is elsewhere, update `BROKER_HOST`/`BROKER_PORT`
   in `dashboard.py` to match that broker.
5. Confirm RX packet count increases and telemetry changes before issuing
   movement commands. `WAITING FOR PICO` with RX 0 means no decoded robot
   telemetry has arrived, even if the dashboard says it connected to Mosquitto.
6. Use Space to resume line following and S to stop. Start with wheels lifted
   and IMU calibration complete, then test on the line. The timed W/A/D/Q/E
   commands retain their existing PWM behavior.

`DHCP WAIT` means the Pico is still waiting for an IP address, so MQTT telemetry
cannot yet flow. Online mode needs the robot and PC to reach the same broker;
offline mode deliberately provides no dashboard connection.

## Further details

- [Encoder implementation, calibration and speed control](docs/ENCODERS_AND_SPEED.md)
- [Minimum-bit ranges, packing and synchronization](docs/MINIMUM_BITS.md)
- [Toolchain, SDK and underlying RP2040 port](docs/GETTING_STARTED.md)
- [IMU implementation and validation](docs/BUDDY4_IMPLEMENTATION.md)
