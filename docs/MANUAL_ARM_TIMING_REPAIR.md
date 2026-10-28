# Manual START never reaches ARMED: timing repair

Updated 28 October 2026 after the user's exported diagnostic log and report that
START can be clicked but MANUAL ARMED never appears. No robot has been flashed
or driven automatically. The newly built files require another manual flash.

## Findings and evidence limits

The uploaded robot-debug.jsonl contains 2000 records over about88 seconds.
Two recorded REQUEST_SCAN commands were accepted. No manual ARM attempt occurs
in that exported window, so it cannot establish the exact rejection reason for
the later failed START attempt.

The IMU reported zero I2C read errors but maximum release lateness117991us,
maximum execution3329us and source ages up to119ms. Eleven of53 orientation
diagnostics lacked the IMU_VALID flag. These are real logged timing/validity
observations, not evidence of calibrated sensor accuracy. The100ms sensor/control
readiness checks can be crossed by such delays. Summary and source-log checksum:
[timing-observation-20261028.json](../validation/timing-observation-20261028.json).

Source inspection found independent timing defects:

- `sh1106_update()` disabled task dispatch during a complete1024-byte bit-banged
  OLED transfer. This prevents higher-priority Safety, Motion and IMU tasks from
  preempting that lower-priority display work. The log does not separately time
  the display, so its exact contribution to the recorded maximum is unmeasured.
- The kernel used a10ms tick. `kernel/tkernel/timer.c` adds TIMER_PERIOD to
  relative waits before quantized expiry. The application requests10ms IMU and
  20ms motion releases; that tick imposes excessive delay for these budgets.
- The MQTT profile also started the legacy verbose IMU console task, although
  the bounded binary diagnostic stream already supplies its information.
- The GUI sent ARM and waited for its state acknowledgement without renewing
  zero-speed HOLD. A delayed state acknowledgement could let an accepted
  session's500ms lease expire before the GUI enabled controls.

## Changes

The display remains preemptible and yields between complete page transactions.
It is the sole owner of its framebuffer and GP14/15 software I2C pins; preemption
stretches clock phases without another task changing those pins. No display
transaction is permitted to hold off the control tasks for an entire frame.

`CNF_TIMER_PERIOD` is now1ms, within the RP2040 port's supported range. It is
included in both firmware manifests and the source-hash checks. The legacy
verbose IMU console task is omitted in MQTT builds; the binary sensor logs remain.

While ARM is awaiting telemetry acknowledgement, the GUI renews only HOLD.
HOLD cannot grant local permission, cannot ARM an unarmed session and requests
zero speed. The one-second acknowledgement timeout sends STOP; the existing
500ms sender-time lease, current-boot/sequence checks, GP20/GP21 and all health
gates remain. Direction buttons remain disabled before MANUAL ARMED.

The GUI correlates firmware ARM rejection records with the queued command's
sequence and keeps rejection/timeout messages visible. A blocked START is styled
grey. An attempt that cannot be queued is identified explicitly. A rejected ARM
cannot enable direction buttons.

## Next test

1. Raise the wheels. Flash the latest **firmware/robocar_mqtt_bench.uf2**; the
   filename is unchanged but the contents are newer. Do not use an older copy
   from Downloads. RPI-RP2 disappearing after copy is normal reboot.
2. Close the old dashboard and reopen **telemetry_gui/run_dashboard.cmd**. Keep
   the broker running and reconnect. Sonar acquisition starts enabled for the
   operator-confirmed wiring. No repeated
   hardware-confirmation checkbox is needed with the latest image.
3. Wait for live telemetry, a calibrated/valid IMU and valid encoders. Leave more
   than25cm forward clearance and use200ms telemetry. Do not start a scan while
   testing manual arming.
4. Press and release **GP20**, then click **START / ENABLE within15 seconds**.
   START itself requests no driving. Wait for MANUAL ARMED before any direction.
5. If it fails, immediately export **All subsystems** after this single attempt.
   Keep the displayed error text. The new log must include the manual attempt,
   unlike the earlier scan-only command window. Inspect command_sequence,
   accepted/rejected outcome, nav_state, start_blockers, ages and timing counters.
6. Compare deadline-counter growth and maximum lateness while idle. Counters
   reset at boot; no particular physical timing improvement is claimed until
   this new image is measured on the robot.

## Software checks and remaining hardware work

`test_oled_preemption` exercises the actual display driver with simulated MMIO,
injects representative higher-priority releases during byte output and verifies
that dispatch stays enabled and all eight page boundaries yield.
`test_control_cadence` models the kernel's relative-delay quantization across15
phases with a3.5ms isolated work budget. The configured tick supports the modeled
10/20ms releases; the former10ms tick loses releases. This is not a hardware
schedulability or CPU-load measurement.

C manual-command tests prove HOLD cannot arm, maintain only zero-speed requests
while awaiting an acknowledgement, and retain lease/replay/fault checks. GUI units
and a real isolated-loopback broker exercise ARM acceptance, correlated rejection,
state acknowledgement, release-to-HOLD, STOP and stale-data shutdown. Current
host evidence covers34 native programs and six Python programs including51 GUI
units. Both final UF2 images match their ELF flash bytes.

Physical manual arming, OLED reliability under preemption, SysTick overhead,
control/sensor deadlines and stopping still require the next hardware trial.
The servo's lack of physical rotation remains a separate unresolved PWM/power/
wiring/mounting check; software angle requests do not verify physical movement.
