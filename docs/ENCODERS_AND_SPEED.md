# Encoders and wheel-speed control

The line controller now requests left/right speeds in cm/s. Two independent wheel
PID controllers compare those requests with encoder measurements and command PWM.
The existing timed straight/turn/U-turn switch cases still use their original PWM
commands; their encoder speeds are measured, but those maneuvers are not yet
distance- or angle-controlled.

## Connections

These are GPIO numbers, not physical header-pin numbers.

| Wheel | Motor outputs | Encoder A (connector 2) | Encoder B (connector 3) |
|---|---|---|---|
| Left | GP10 / GP11 (M2) | GP0 | GP1 |
| Right | GP8 / GP9 (M1) | GP26 | GP27 |

Encoder connector 1 is GND and connector 4 is encoder power, shown as 3.3 V in
your wiring diagram. Connector 5/6 remain motor-driver connections.

GP0/GP1 previously carried UART0. With encoders enabled, the UART console mirror
and sample serial driver are disabled. GP26/GP27 are released from the sample ADC
driver. Build with `CONSOLE=usb_cdc`; use USB for logging. Early UART diagnostics
are no longer available. The driver configures encoder pins as inputs with
pull-ups and Schmitt input hysteresis.

Both edges of both A/B channels are counted (x4 quadrature). GPIO IRQ 13 and the
per-core interrupt-enable registers follow the
[RP2040 GPIO and interrupt documentation](https://datasheets.raspberrypi.com/rp2040/rp2040-datasheet.pdf).
The ISR only decodes transitions and publishes atomic counters. Tasks read a
coherent snapshot using an atomic sequence counter; no task mutex or logging runs
inside the ISR. Invalid two-bit transitions are counted instead of guessed.

### If hand movement does not change the counts

While uncalibrated, the last OLED row shows `CAL AB L:11 R:11` (the digits are
live A/B input levels, not speed or counts). This reads GPIO directly and does
not depend on the encoder interrupt. Turn one wheel very slowly and pause at
different positions; each of that wheel's two digits should take both 0 and 1
values. The screen refreshes every 200 ms and can miss brief states.

If both digits remain 11, check encoder supply, common ground, connector contact
and the A/B signal wires; pull-ups also read 11 with disconnected signals. If a
digit stays 0, it may be held low or shorted to ground. One working channel alone
can make the quadrature count alternate up/down and appear unchanged. These are
diagnostic clues, not proof of a particular wiring fault. If both A/B inputs
change but totals remain fixed, investigate the interrupt/decoder path next.

GP numbers are different from the Pico's physical header positions:

| Signal | GPIO | Pico physical header pin |
|---|---|---|
| Left A | GP0 | 1 |
| Left B | GP1 | 2 |
| Right A | GP26 | 31 |
| Right B | GP27 | 32 |

See the [official Pico W pinout](https://datasheets.raspberrypi.com/picow/PicoW-A4-Pinout.pdf).
Check encoder connector 1 reaches common GND and connector 4 reaches the encoder
supply shown as 3.3 V in your diagram; motor power on connector 5/6 does not
power the encoder electronics. Power off before changing connections.

## Calibrate without resolution or gearbox specifications

The current `config/robot_hardware.h` settings, preserved from the teammate's
2026-11-02 wheel-assignment correction, are
**9397 counts/metre left** and **10300 counts/metre right** after the 2 November
physical wheel swap, with both polarity
settings at `1`. These replace the earlier 100 cm measurements of 12128 and
11937 counts/metre. Repeat calibration to check consistency and avoid wheel slip.
See the [build and test guide](../ROBOCAR_BUILD_AND_TEST.md) for a repeatable
200 cm measurement procedure.

The settings were initially **zero**, which deliberately keeps the motors stopped,
including manual commands. To return to uncalibrated mode, set both constants to
zero and rebuild/flash. Raw counts still appear in USB `[ENC]` logs and on the dashboard.
You can calibrate while disarmed and without a Wi-Fi connection using USB logs.

1. Build and flash the uncalibrated image. Record both starting counts.
2. Roll the robot slowly **forward and straight over 100 cm**, with both wheels
   touching the floor. Record both ending counts. Avoid slipping or turning.
3. Compute the conversion with your measured numbers:

   ```bash
   python tools/calibrate_encoders.py \
     --left-start 0 --left-end YOUR_LEFT_COUNT \
     --right-start 0 --right-end YOUR_RIGHT_COUNT \
     --distance-cm 100
   ```

4. Enter the two resulting positive values in `config/robot_hardware.h`. If a
   wheel's counts decreased during forward travel, reverse its `*_POLARITY`
   setting from `1` to `-1`. The script handles unsigned counter wrap.
5. Rebuild and flash. While still disarmed, verify that rolling forward increases
   both counts and produces positive speed readings. Then use the updated
   dashboard to start the car.

The conversion is `speed_cm_s = delta_counts * 100 / counts_per_metre / dt_seconds`.
Calibration and driving use the same x4 counting method. Measuring travel directly
includes the gearbox and effective wheel circumference, so the approximate
6–6.3 cm diameter and unknown gearbox ratio do not need to be entered.

Repeat the measurement and compare counts over the same distance before relying
on it. Actual speed accuracy depends on count resolution, slip, wiring quality,
and the sampling interval; storing 0.1 cm/s does not establish 0.1 cm/s accuracy.

## Settings and tuning

Edit `app_program/robot_state.c`. Speeds use **tenths of cm/s** and gains use
**thousandths**. No floating-point settings are stored in application firmware.

```c
g_state.base_speed_dcms = 150;  /* 15.0 cm/s */

/* Line steering: output is a speed correction in cm/s. */
g_state.kp_gain = 14000;        /* Kp = 14.000 */
g_state.ki_gain = 0;            /* Ki = 0.000 */
g_state.kd_gain = 150;          /* Kd = 0.150 */

/* Wheel controllers: output is PWM duty percent. Tune each side separately. */
g_state.left_kp_gain = 1000;    /* Kp = 1.000 */
g_state.left_ki_gain = 2000;    /* Ki = 2.000 */
g_state.left_kd_gain = 0;
```

Right-wheel settings have the same defaults. These are starting values, not
hardware-qualified gains. The line gains now produce cm/s corrections rather
than direct PWM corrections, so the previous tuning needs rechecking.

The PID implementation uses actual microsecond intervals, conditional integration,
integral bounds, and zero derivative on the first sample after reset. Wheel PID
limits match the existing automatic PWM limits of -20% to +55%. Zero wheel targets
clear that wheel's controller and command zero PWM. Pausing, changing action,
invalid feedback, or a long sampling gap clears controller history.

Speed is sampled about every 50–60 ms. Each wheel may have up to two new invalid
A/B transitions in one sample without stopping. Three or more in one sample,
or three consecutive affected samples on the same wheel (normally 150–180 ms),
invalidate feedback and stop motion. A clean sample resets that wheel's streak.
The OLED `BAD` numbers remain lifetime totals: an unchanged `BAD R: 1` does not
keep triggering a fault. Tolerated samples calculate fresh speed from the legal
transitions actually counted; missing movement is not reconstructed, so noisy
samples can underestimate speed. This tolerance does not repair encoder signals.

The limits are `ROBOT_ENCODER_BAD_TRANSITIONS_PER_SAMPLE` (default `2`) and
`ROBOT_ENCODER_BAD_SAMPLE_LIMIT` (default `3`, allowed `1..3`) in
`config/robot_hardware.h`. Set the transition allowance to `0` to restore strict
rejection of any new invalid transition. Each wheel's streak uses two bits.
Intervals above 250 ms, counter regression/saturation, missing calibration, or
speeds outside the agreed ±100.0 cm/s range still invalidate feedback immediately.
For autonomous line following, duty of at least 30%, target at least 5 cm/s and
measured speed at most 0.2 cm/s for one second latch a stall fault. STOP/disarming
clears the latch. Invalid-transition counters saturate at 65535; saturation keeps
feedback invalid until reboot. These checks do not prove that every lost edge is
detected; pulse capture and timing still need verification on the robot.

## MQTT and build

### Offline wheel-speed test (currently selected)

`ROBOT_OFFLINE_TEST` is currently `1`, and `ROBOT_WHEEL_SPEED_TEST` defaults to
that value in `config/robot_hardware.h`. Build this mode with no radio/network stack:

```bash
make -C build_make -j8 SMP=1 CONSOLE=usb_cdc WIFI=none \
  PICO_SDK_PATH=../sdk/pico-sdk
```

The output is `build_make/mtk3pico_smp1_usb_cdc.uf2`. The named files
`build_make/robocar_speed_pid_test.uf2` and `build_make/robocar_speed_pid_tolerant.uf2`
are manual copies from earlier builds; make does not refresh them automatically.
Flash the generated output to include your latest settings.
No Wi-Fi, broker, dashboard, line or
IMU calibration is needed. The IMU, diagnostics and perception tasks are not
started for this bench test. Lift the drive wheels for the first run. Once
calibration and encoder feedback are ready, a five-second delay starts; then both
wheels are requested to turn at `base_speed_dcms` (currently 15.0 cm/s) for ten
seconds, followed by a stop. Reset starts a new test. Remove power to stop
immediately; the MQTT dashboard has no connection or control in this mode.

The existing wheel PID path remains in use. The line error is forced to zero and
barcode polling is skipped in bench mode, giving equal wheel-speed targets.
The original timed action cases remain intact. Encoder calibration/validity and
the motor-stall latch still gate motion. A fault during the run ends the test and
it does not auto-resume. Obstacle perception is not running in this bench mode.
The OLED prefix is `SPEED:` and it shows PWM, target cm/s, raw encoder totals,
invalid transition totals (`BAD`) and measured wheel cm/s. Encoder speed is
fed back to each PID as `target - measured`; the PID output is PWM duty percent.
The configured wheel gains are Kp=1.000, Ki=2.000, Kd=0.000, so the initial tuning
uses P and I terms. Changing Kd enables the derivative term in the same controller.
Observe `cm/s left/right` on the OLED, or the USB `[ENC]` logs (the `speed10`
values are tenths of cm/s). The wrap-safe millisecond timer stays private to the
motion task. The two-bit offline phase and three-bit stop reason are copied
under the state mutex for the OLED. The MQTT wire format does not change.
Speed is still configured at 15.0 cm/s; controller gains need robot tests.

The top OLED row distinguishes waiting, startup delay, running and test done.
The second row shows `D:` remaining delay seconds, `U:` hardware-clock uptime
seconds modulo 1000, and `R:` countdown restarts (saturates at `15+`). With the
current configuration D should count 5 to 0 and U should advance once per real
second. The delay restarts if a sensor prerequisite fails; the third row retains
the most recent restart reason while another countdown runs. This helps reveal
brief invalid encoder samples that the slower OLED refresh can otherwise miss.
After a stop, the next status row retains the reason (time limit, encoder data,
motor stall, obstacle, IMU or barcode/command). `PWM L:/R:` shows the signed
commands while running; the commands become zero after stopping. A nonzero PWM
command does not prove that electrical power reaches the motor or that it turns.

Board startup explicitly starts the watchdog tick at one microsecond per tick,
releases the TIMER peripheral from reset, and clears its software pause flag.
This supplies the raw clock used by the countdown, encoder speed, PID and IMU
timestamps independently of SysTick or whether the Wi-Fi stack is linked. It
does not enable watchdog resets. See the [RP2040 timer/watchdog documentation](https://datasheets.raspberrypi.com/rp2040/rp2040-datasheet.pdf),
sections 4.6 and 4.7. Compare U with a real stopwatch on the robot; host tests
cannot verify the physical clock frequency.

For the offline line-follow test, leave `ROBOT_OFFLINE_TEST=1` and set
`ROBOT_WHEEL_SPEED_TEST` to `0`, then rebuild/flash. That mode starts the IMU and
perception tasks again and requires startup IMU calibration. Line sensors and
barcode mappings then control steering/actions during the ten-second run.

To restore dashboard operation, set `ROBOT_OFFLINE_TEST` to `0`, rebuild using the
Wi-Fi command below, and flash that image. Reusing an older online UF2 will not
include later source/configuration changes.

### Wi-Fi recovery after reset or a dropped link

The radio-owner task retries a failed/timed-out association after a five-second
backoff. Association is allowed 30 seconds; once associated, obtaining an IPv4
address is allowed another 30 seconds. A dropped link or lost address re-enters
this policy. On failure it leaves the AP, clears the old DHCP address and restarts
DHCP while the link is down; radio polling continues during the backoff, then it
joins again. Healthy connections are left alone. A late DHCP lease can update
the diagnostic result even after its timeout was recorded.

The retry timer is a wrap-safe 32-bit millisecond clock and its five phases use
three bits; no extra application snapshot or MQTT fields are added. Host tests
cover timeout, backoff, recovery and timer wrap. Router-specific association and
DHCP reliability still need testing on the Pico. This does not recover a failed
radio hardware initialization, and it does not change router settings.

Use the updated `dashboard.py` with `robot_protocol.py`. The dashboard displays
raw counts and measured cm/s. Application commands are binary now:

| Command | One-byte payload |
|---|---|
| STOP | `00` |
| RUN / START / RESUME | `01` |
| STRAIGHT | `02` |
| LEFT | `03` |
| RIGHT | `04` |
| UTURN_L | `05` |
| UTURN_R | `06` |

`robot_protocol.encode_mapping()` produces two-byte barcode mappings. Old JSON
telemetry and `CMD:...` text commands are replaced by the binary format.
Transport parsing preserves zero bytes and accepts split/coalesced TCP packets.

From the WSL project directory:

```bash
make -C tests test -j8
make -C build_make -j8 SMP=1 CONSOLE=usb_cdc WIFI=cyw43 WIFI_JOIN=1 \
  WIFI_NETIF=1 WIFI_DHCP=1 WIFI_DNS=1 WIFI_UDP=1 WIFI_TCP=1 \
  PICO_SDK_PATH=../sdk/pico-sdk
```

Output: `build_make/mtk3pico_smp1_usb_cdc_wifi_tcp.uf2`. New C modules are included
automatically. The broker configuration uses `config/mqtt_broker.h` when present,
otherwise the existing `MQTT_BROKER_IP` in local Wi-Fi settings.

The software tests and ARM build pass. Encoder polarity, calibration, maximum
edge rate, real wheel response, and IMU performance still need hardware checks.
