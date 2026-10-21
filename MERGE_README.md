# Marcus + Gavin integration, 21 October 2026

This is a source integration of Marcus's uploaded branch snapshot
`9f6aeebb3fd4ba4e0e0aa6810e646899025ebb14` with Gavin's Buddy 4 integration
(`0fc8b17` plus the kernel header fix, initialization diagnostics and readable
serial display supplied during this session). No access to the Mac's working
folder was available; unknown subsequent local edits are not incorporated.

## What is combined

- Marcus: separate motion, perception, OLED and telemetry tasks; PD line following,
  barcode actions, ultrasonic and servo drivers, SH1106 OLED on GP14/GP15.
- Gavin: dedicated IMU owner task, calibration and 90-degree axis conversion,
  protected snapshots/fault bit, eight-byte IMU MQTT payload on `robocar/imu`,
  binary-safe MQTT publishing, decoder, tests and readable serial diagnostics.
- Perception never opens the IMU device; its old zero-returning stub is replaced
  with a shared-report compatibility adapter. OLED reads real IMU data and marks
  unavailable measurements. H* on OLED denotes experimental height in mm.
- Real priority-inheritance locking replaces empty RobotState lock functions.
  Consumers copy state under the mutex and perform I/O outside it. Incoming
  commands are queued without waiting and applied by the telemetry task.
- Directional commands start their maneuver timer on action entry; right U-turn
  now uses the opposite motor directions to left U-turn.
- Old ST7567/demo modules deleted in Marcus's branch are removed here too.
- The root `task_wifi.c` from Marcus is retained as an unbuilt reference. The
  active firmware uses the existing kernel/libwifi path and build_buddy4.sh.

## Hardware setting to resolve before ultrasonic use

**GP16 remains your RIGHT IR sensor.** Marcus's original ultrasonic TRIG=GP16
would drive that input, so ultrasonic acquisition is disabled by default.

In `config/robot_hardware.h`, the proposed ultrasonic wiring is TRIG=GP18,
ECHO=GP17. Rewire and confirm those pins first, then set
`ROBOT_ULTRASONIC_ENABLED` to 1. Until then, the OLED shows US: -- and ultrasonic
obstacle blocking is unavailable. A build guard rejects the IR pin conflict.
Servo initialization centers the GP12 servo even while drive motors are stopped.

| Function | GPIO |
|---|---|
| IMU SDA / SCL | 4 / 5 |
| Left / right line sensor | 2 / 16 |
| Barcode | 7 |
| Motor inputs | 8, 9, 10, 11 |
| Servo | 12 |
| SH1106 SDA / SCL | 14 / 15 |
| Proposed ultrasonic trigger / echo | 18 / 17 |

## Motor behavior retained

Drive motors start stopped. Motion is gated until initial IMU calibration and
valid samples, Wi-Fi/MQTT availability, and a run or directional command. A
runtime IMU fault alone does not command a motor stop. Ultrasonic timeout retains
Marcus's policy (no obstacle asserted); this is not a validated fail-safe policy.

## Configuration and build

Keep your existing ignored local config headers: wifi_credentials.h,
mqtt_broker.h, udp_test_config.h, tcp_test_config.h, network_config.h if present.
The ZIP contains no credentials. Use mqtt_broker.h for the broker address;
remove duplicate MQTT_BROKER_IP/PORT definitions from wifi_credentials.h if any.

Run in the project root:

```bash
bash tools/test_buddy4.sh
bash tools/check_merged_tasks.sh
bash tools/build_buddy4.sh
```

The UF2 output remains `build_make/mtk3pico_smp1_usb_cdc_wifi_tcp.uf2`.
This package contains source only, not a newly built UF2.

## Validation and limits

Host IMU/codec/runtime/fault-recovery/packet/decoder tests passed. The added
RobotState concurrent-access test passed with a pthread mutex model. All merged
application tasks passed syntax checks using the real kernel headers for SMP
and single-core profiles, both with ultrasonic enabled and disabled.

An ARM compiler/Pico SDK were not available here, so a complete RP2040 firmware
link and hardware validation remain required on the Mac. Existing timing
OVERRUN is NOT fixed. Ultrasonic busy waits, OLED bit banging, diagnostics,
scheduling and I2C latency can affect timing and must be measured together.
Task stack sizes are starting allocations, not measured high-water marks.
The MQTT command queue is bounded: commands may be dropped when full; this is
not a guaranteed emergency-stop channel. Existing TCP parsing and lwIP callback
coordination have not been comprehensively redesigned or validated. Repeated
identical manual commands do not restart an active maneuver's timer.

Hump height remains experimental acceleration integration; pitch plus encoder
height is not implemented. The eight-byte IMU packet is a dedicated topic, not
a final eight-byte whole-robot packet. Legacy robot telemetry is still JSON and
commands are still text. No new accuracy or real-time guarantees are claimed.

## Applying to the existing Git folder

`tools/merge_marcus_local.sh` creates a backup branch for tracked local edits,
fetches the exact Marcus commit above, creates a new integration branch, starts
a real Git merge, and applies the reviewed source resolutions. It does not
commit the merge or push. Local ignored configuration headers are not copied.
If further conflicts remain, it stops for review; do not discard local files.
Run the host checks and Mac build before committing the merge. Your existing
project folder and buildrobo alias remain the same.
