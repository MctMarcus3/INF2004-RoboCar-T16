# Buddy 4 - LSM303DLHC Motion and Terrain Monitoring

Complete starting implementation for the INF2004 Buddy 4 subsystem using a
Raspberry Pi Pico W, Pico C SDK, and the LSM303DLHC eCompass sensor.

## What is included

- LSM303DLHC I2C driver for the accelerometer and magnetometer
- Pico W I2C0 configuration using SDA GP4 and SCL GP5
- Stationary accelerometer calibration
- Roll and pitch calculation with low-pass filtering
- Tilt-compensated magnetic heading
- Approximate magnetic turn-rate monitoring
- Motion classification
- Sudden-impact detection
- Hump climbing/descending state machine
- Experimental hump-height integration
- Highest completed hump tracking
- Stable `buddy4_report_t` interface for the vehicle controller
- Standalone Pico SDK example
- micro T-Kernel task integration template
- Host-side algorithm tests

## Important hardware fact

The LSM303DLHC contains a 3-axis accelerometer and a 3-axis magnetometer. It
does **not** contain a gyroscope. Therefore this implementation does not invent
`gx`, `gy`, or `gz` readings. Turning is estimated from change in magnetic
heading, and tilt is filtered accelerometer tilt.

## Wiring

| LSM303DLHC | Raspberry Pi Pico W |
| --- | --- |
| VIN / 3V3 | 3V3(OUT) |
| GND | GND |
| SDA | GP4 (physical pin 6) |
| SCL | GP5 (physical pin 7) |

The code uses:

```c
#define BUDDY4_DEFAULT_SDA_PIN 4U
#define BUDDY4_DEFAULT_SCL_PIN 5U
```

Do not connect SCL to GP4 and SDA to GP5. For I2C0, GP4 is SDA and GP5 is SCL.
Most LSM303DLHC breakout boards already include I2C pull-up resistors. The code
also enables the RP2040's weak internal pull-ups.

## Sensor configuration

| Block | I2C address | Configuration |
| --- | --- | --- |
| Accelerometer | `0x19` | 100 Hz, XYZ enabled, high-resolution, +/-2 g |
| Magnetometer | `0x1E` | 75 Hz, continuous conversion, +/-1.3 gauss |

The driver checks the magnetometer identification bytes for `H43` before
continuing.

## Required mounting orientation

The supplied algorithm assumes:

```text
+X = vehicle forward
+Y = vehicle left
+Z = vehicle up
```

Mount the sensor board to match those directions. If the board labels point in
other directions, remap/sign-change the three axes immediately after the raw
conversion in `src/lsm303dlhc.c`. Do not tune hump thresholds until the axes
are correct.

## Build for the Pico W

Prerequisites:

- ARM GNU toolchain
- CMake
- Raspberry Pi Pico SDK
- `PICO_SDK_PATH` pointing to the SDK directory

On macOS, from the project directory:

```sh
export PICO_SDK_PATH="$HOME/pico/pico-sdk"
cmake -S . -B build -DPICO_BOARD=pico_w
cmake --build build -j
```

The firmware files will appear under `build/`, including:

```text
build/buddy4_lsm303dlhc.uf2
```

Hold the Pico W `BOOTSEL` button while connecting USB, then copy the UF2 file
onto the `RPI-RP2` drive.

USB serial output is enabled and UART output is disabled. Open the serial port
at any normal terminal baud setting; USB CDC does not use the UART baud rate.

## Startup behaviour

1. The program configures I2C0 on GP4/GP5.
2. It checks and configures the LSM303DLHC.
3. It asks you to keep the vehicle still and level.
4. It collects 200 readings over about two seconds.
5. It starts printing a report about ten times per second.

Example output:

```text
pitch=   5.31 roll=   0.42 heading= 126.80 turn=  18.20 acc= 1.04g state=climbing event=climbing_hump height=0.011m max=0.000m
HUMP_COMPLETE: number=1 height=0.057m highest=0.057m
```

## Main API for the team

```c
buddy4_t buddy;

buddy4_init(&buddy, i2c0, 4U, 5U);
buddy4_calibrate_stationary(&buddy, 200U, 10U);

for (;;)
{
    if (buddy4_update(&buddy))
    {
        const buddy4_report_t *report = buddy4_get_report(&buddy);
        /* Send report to the central vehicle controller. */
    }
    sleep_ms(10U);
}
```

The controller-facing report contains:

- pitch, roll, and heading
- approximate turn rate
- acceleration magnitude
- current, last, and maximum hump height
- completed hump count
- hump state and motion event
- collision and hump-completed flags
- timestamp

## Motion-event priority

Only one primary event is reported at a time. Priority is:

1. Sudden impact
2. Climbing hump
3. Descending hump
4. Turning
5. Accelerating
6. Stationary
7. Moving

Individual values and flags remain available even when another event has
higher priority.

## micro T-Kernel integration

`integration/buddy4_tkernel_task.c` shows a 10 ms periodic task and where to
send `buddy4_report_t` to the controller. It is not included in the standalone
CMake target because the exact micro T-Kernel port, include directory, and
team scheduler configuration must come from the team's main repository.

Add these files to the RTOS project:

```text
src/buddy4.c
src/imu_monitor.c
src/lsm303dlhc.c
integration/buddy4_tkernel_task.c
include/*.h
```

Then add `buddy4_create_task()` to the team's RTOS startup sequence. Confirm
the task priority and stack size with the team before integration.

## Run the algorithm tests on macOS/Linux

The processing module does not depend on Pico hardware, so it has a native
test:

```sh
cd tests
make test
```

This tests calibration, stationary tilt, a complete climb/descend hump
sequence, magnetic turning, and sudden-impact classification.

## What must be tuned on the real vehicle

The values in `imu_monitor_default_config()` are safe starting values, not
measurements from your exact chassis. Follow `docs/TUNING.md` and record your
test data before choosing final thresholds.

## Accuracy limitations you must mention in the report

- The sensor has no gyroscope, so fast angle and turn-rate measurements are
  less stable than a 6-axis IMU.
- Motors, high-current wires, magnets, and steel can disturb the magnetometer.
- An inertial sensor cannot reliably distinguish a perfectly smooth,
  constant-speed vehicle from a stationary vehicle without wheel/motor data.
- Hump height is obtained by double-integrating acceleration and will drift.
  It is an experimental estimate that requires test-course calibration.
- Pitch computed from an accelerometer is temporarily affected by vehicle
  acceleration and braking.

These are sensor limitations, not problems that should be hidden in software.

## File map

```text
include/lsm303dlhc.h       Sensor driver interface
src/lsm303dlhc.c           I2C registers and unit conversion
include/imu_monitor.h      Processing types and configuration
src/imu_monitor.c          Calibration, tilt, events, hump algorithm
include/buddy4.h           Controller-facing subsystem API
src/buddy4.c               Sensor/algorithm wrapper
src/main.c                 Standalone Pico example
integration/               micro T-Kernel task template
tests/                     Native algorithm test
docs/TUNING.md             Real-vehicle test procedure
```
