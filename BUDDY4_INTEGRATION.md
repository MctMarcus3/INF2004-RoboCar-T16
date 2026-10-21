# Buddy 4 on micro T-Kernel 3.0

This tree runs the LSM303DLHC monitoring code as a real micro T-Kernel task.
It is no longer the standalone Pico SDK `while (true)` application.

## Hardware

| LSM303DLHC | Raspberry Pi Pico W |
| --- | --- |
| VIN / 3V3 | 3V3(OUT) |
| GND | GND |
| SDA | GP4 (physical pin 6) |
| SCL | GP5 (physical pin 7) |

The RP2040 I2C0 driver in
`device/i2c/sysdepend/rp2040/i2c_rp2040.c` has been changed from GP8/GP9 to
GP4/GP5 to match this wiring.

## Architecture

- `app_program/app_main.c` creates the Buddy 4 task and the LED liveness task.
- In an SMP build, the Buddy 4 task is pinned to processor 1 (physical core 0).
- Only the Buddy 4 task accesses I2C0 and the LSM303DLHC.
- The sensor is sampled every 10 ms and serial output is produced every 100 ms.
- Startup calibration collects 200 stationary samples over about two seconds.
- `app_program/lsm303dlhc_utk.c` uses the micro T-Kernel `iica` device API.
- `app_program/imu_monitor.c` contains the platform-independent algorithm.

The accelerometer is configured for 100 Hz, high-resolution, +/-4 g. The
magnetometer is configured for 75 Hz, continuous conversion, +/-1.3 gauss.

## Build on macOS

The USB-CDC build preserves the `/dev/cu.usbmodem*` serial workflow:

```sh
cd build_make
make clean
make SMP=1 CONSOLE=usb_cdc PICO_SDK_PATH="$HOME/pico/pico-sdk" -j8
```

Expected firmware:

```text
build_make/mtk3pico_smp1_usb_cdc.uf2
```

For a single-core diagnostic build:

```sh
cd build_make
make clean
make SMP=0 CONSOLE=usb_cdc PICO_SDK_PATH="$HOME/pico/pico-sdk" -j8
```

## Serial monitor

After flashing the UF2:

```sh
ls /dev/cu.usbmodem*
screen /dev/cu.usbmodem1101 115200
```

Replace `usbmodem1101` if macOS reports a different device. To exit GNU
Screen, press `Ctrl-A`, release both keys, then press `\` and confirm with
`y`.

## Host-side algorithm test

```sh
cd tests
make clean
make test
```

This test does not exercise the RP2040 kernel, I2C peripheral, or physical
sensor. The final verification is a successful ARM build followed by a Pico W
hardware test.

## Expected startup output

```text
=== Buddy 4 / micro T-Kernel 3.0 ===
SMP build: sensor task pinned to processor 1
I2C0: SDA=GP4, SCL=GP5
Keep the vehicle still and level for calibration...
Calibration complete
```

The regular report still includes pitch, roll, heading, turn rate,
acceleration, hump state, motion event, current height, last height and maximum
height. A collision remains latched for 300 ms so the controller and serial
reporter can observe it.

## Current accuracy limits

- The LSM303DLHC has no gyroscope. Turn rate is estimated from magnetic
  heading changes.
- Magnetometer readings can be disturbed by motors, high-current wiring and
  steel parts.
- Hump height is experimental double integration and must be calibrated on the
  real vehicle.
- Collision threshold `1.5 g` is a starting value and must be validated using
  recorded runs.
