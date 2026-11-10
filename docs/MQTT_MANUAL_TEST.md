# GUI movement over MQTT: separate bench firmware

See [Auto scan and calibration](AUTO_SCAN_AND_CALIBRATION.md) for the sensor controls.

Added at the user's request on 27 October 2026. The GUI publishes binary commands
to the configured command topic; the Pico receives them through its existing
radio-owner/queue/task path. The motor task remains the sole motor driver owner.

There are two images:

| Image | GP20 behaviour | MQTT driving |
|---|---|---|
| `firmware/robocar_full_system.uf2` | Requests autonomous mission start | Disabled; assessment diagnostics/configuration only |
| `firmware/robocar_mqtt_bench.uf2` | Optional local permission | Dashboard START, held direction commands, HOLD and STOP |

The bench image runs the integrated sensing/telemetry tasks and supports
dashboard arming without GP20. Week 6 FR8 prohibits
MQTT remote driving in the assessment design; these controls are explicitly a
separate bench profile. Flash the full-system image again to return to that
assessment behaviour. The GUI alone cannot add driving to an older/assessment
firmware: its transport rejects these command lengths and its handler is absent.

## First use

1. Keep the wheels raised for initial direction/stop checks and keep access to
   GP21 and the power switch. These MQTT buttons are not a certified emergency
   stop. Do not perform the initial checks on the floor.
2. Flash **robocar_mqtt_bench.uf2** manually using BOOTSEL/RPI-RP2 as before.
   No tool has flashed or driven your robot during this work.
3. Close and reopen `telemetry_gui/run_dashboard.cmd` to load the updated GUI.
   Keep the laptop broker running. Saved network settings should reload; if
   necessary, use USB Apply and Save again. Check live Pico telemetry/heartbeat.
4. Sonar acquisition enables automatically for the wiring you have confirmed.
   No USB hardware-confirmation checkbox is required after restart. This boot
   setting does not measure ECHO voltage, prove servo movement or arm the motors.
5. Wait for level/stationary IMU calibration and valid encoders. START works
   while stopped at any clearance. All movement requires a fresh centred
   range reading. Forward and turns stop at **15 cm or less**. Reverse still
   needs visual supervision and a clear path behind the robot.
6. Use the always-visible **Manual MQTT bench controls** panel with 200 ms
   telemetry and a trusted, access-controlled broker. The bench image and your
   click on **START / ENABLE** are the two opt-in steps.
7. Click **START / ENABLE**. Wait for **ARMED · READY**. The dashboard requires
   an accepted ARM result with the matching command sequence and a fresh armed
   report from the same robot boot.
   START enables the manual session; it does not itself drive or start autonomy.
8. Hold **Forward**, **Backward**, **Turn Left** or **Turn Right**. The dashboard
   shows acceptance and the returned targets separately. Straight driving requests
   **10 cm/s** with a 35% PWM cap. Turns request **6 cm/s per wheel** in opposite
   directions with a 30% PWM cap. Release returns to zero target. Verify the
   updated speeds, turn directions and stopping on the robot.
9. **STOP / disarm** ends the session. **GP21** provides the local stop. A stop,
   timeout, disconnect or fault requires a new **START / ENABLE** after the
   robot stops. The firmware rejects remote ARM for 520 ms after a stop so
   queued ARM packets from before the stop can expire. Holding GP21 inhibits ARM.

The bench controller raises the proportional gain for a nearly stopped wheel
with a nonzero target. This can start the wheel at its duty cap.
Each wheel returns to its normal gains once its encoder
reports rotation. The control pad's **PWM L/R** readout reports commanded duty.
If targets and PWM are present but the wheels remain still, check the Robo Pico
power switch and motor supply with the wheels raised.

Use the default 200 ms telemetry period while testing. Telemetry older than
500 ms disables the GUI controls. Keep the GUI in focus: changing windows,
closing it, disconnecting or receiving stale/rebooted data ends its session.
No previously held direction resumes automatically on reconnect/focus return.
Reverse/turn tests require visual supervision: this robot has no rear/side
proximity coverage proving those paths clear.

## Command and safety contract

The separate bench command contains **85 meaningful bits in 11 bytes**, LSB-first:

| Field | Bits | Contract |
|---|---:|---|
| Extended opcode | 2 | Value 3; ordinary diagnostic codec remains unchanged |
| Operation | 3 | STOP0, ARM1, HOLD2, FORWARD3, BACKWARD4, LEFT5, RIGHT6; 7 rejected |
| Target boot session | 32 | Must equal the current nonzero Pico session |
| Command sequence | 16 | Strict forward modulo progression; duplicates/old words rejected |
| Pico-relative issue time | 32 | Estimated from recent telemetry and PC monotonic elapsed time |
| Zero padding | 3 | Nonzero padding rejected |

Commands use QoS0 and retain=false. No textual driving messages or raw PWM are
accepted. Speeds/directions are fixed. On this chassis LEFT uses positive
left and negative right targets, and RIGHT reverses that pair. The current
telemetry frame stays at 135 bytes. Existing four-bit command outcomes now
also identify Pico Wi-Fi loss, Pico broker loss and GP21 stop.

The GUI renews HOLD/direction at its nominal 100 ms tick. ARM/movement must arrive
before the **500 ms issue-time deadline**; the lease is not extended from a late
packet's receipt time. At most 20 ms of ahead-clock skew is accepted and the
resulting lease is capped at 500 ms from receipt. Wrong boot, old issue time,
duplicate sequence, malformed fields, link loss, stale range/control data,
invalid encoders, disabled sonar acquisition and Safety faults cannot grant
motion. Motor output rechecks live manual permission under the state mutex.
The 500 ms deadline is a software limit plus scheduling/actuator response; physical
stop latency and braking distance remain unmeasured.
The bench cutoff reuses the project's 15 cm close-range guard as a provisional
software setting. Measure braking distance at the new speed on the intended
surface before relying on it. A missing range leaves an idle session armed
with zero targets. It blocks movement and disarms a moving session.

The stall monitor also covers manual commands at their capped duty: a 20% duty
threshold and one-second no-motion interval are exercised in the host feedback
test. These thresholds still require chassis/load testing.

Session/time/sequence checks reject stale replay; they are not cryptographic
authentication. Use a trusted isolated development network and broker access
controls. An authorized peer on the same broker is not given a separate operator
identity by this compact bench protocol.

## Build, software evidence and remaining hardware work

```powershell
.\tools\build_full_system.ps1 -ManualTest
python tools/verify_firmware.py --elf build_make/robocar_mqtt_bench.elf --uf2 build_make/robocar_mqtt_bench.uf2 --output validation/manual-firmware-manifest.json --manual-test
```

`MQTT_MANUAL_TEST=1` selects the handler and eleven-byte bridge. Default zero
retains the two-byte assessment bridge and has no linked manual handler.
`validation/manual-firmware-manifest.json` identifies the exact bench artifact,
its source hashes and memory use; the normal manifest identifies the assessment
image separately. Both builds keep the reserved saved-profile flash sectors.

Software checks passed:

- `test_mqtt_manual`: real C handler, C/Python golden vector, local enable,
  four target directions, HOLD/STOP, command/time wrap, delayed/replayed/wrong-boot
  rejection, sender-based expiry and health-gate inhibition.
- `test_manual_assessment`: manual API disabled in the normal profile.
- `test_buddy1_network_manual`: the actual adapter accepts fragmented eleven-byte
  messages in the bench profile; the normal adapter still rejects them.
- Six new desktop unit tests cover framing, opt-in/acknowledgement, held/released
  buttons, focus/staleness/reboot inhibition and no automatic resume.
- Five real local Mosquitto/Qt checks in
  `telemetry_gui/manual-integration-results.json`. Its PC fixture uses the Pico
  source flag to exercise capability gating, on isolated loopback topics only.
  It does not emulate physical motors, USB, actual MCU scheduling or sensors.

Physical motor direction, achievable speed, PID behaviour at the output ceiling,
local/remote stopping latency, Wi-Fi loss during movement and safe chassis motion
remain unverified. No movement commands were sent to the connected real robot.


For the updated build/readiness messages, manual button unlock steps and stopped
ultrasonic scan workflow, see [GUI controls and scan testing](GUI_CONTROL_AND_SCAN.md).


### ARM timing repair after the uploaded hardware log

The latest images use a supported1ms kernel tick and a preemptible OLED update.
The MQTT profile no longer starts the older verbose IMU console task. The GUI
waits for the matching ARM result before sending HOLD. This gives the dashboard
time to read the ARM result before the next command can replace it. A matching firmware
rejection or a one-second acknowledgement timeout is shown persistently. Disabled
START styling is explicitly grey. See [ARM timing repair](MANUAL_ARM_TIMING_REPAIR.md)
for evidence and the next manual-flash test. The500ms sender-based lease and all
sensor/local-stop checks are retained.

The isolated Mosquitto test sends actual dashboard packets to the native C
command handler and returns its acceptance result and requested wheel targets
in synthetic telemetry. This checks the software command path, including
release, STOP and reconnect. Physical direction and stopping still require a
raised-wheel test.

### Held turns and stop reports

On the bench image, a single clean forward no-return during an already
accepted turn can reuse the last median only until it is 200 ms old. Its
timestamp stays at the original measurement time. A second miss, malformed
echo, or expired range stops the turn. This grace cannot start or change a
movement. With the rolling range established, a fresh echo of 15 cm or less
reaches the forward/turn stop gate immediately. GP21, link stops, and the
500 ms command lease apply throughout.

Read **Manual MQTT controls** and filter **Debug logs** to **Commands** and
**Network**. The dashboard reports its own stale-telemetry and broker events
separately from the Pico's stop report. The latter records the reason and the
stop uptime, or a saturated age after a long outage. Press **START / ENABLE**
again once live telemetry and the stopped robot are back. The full telemetry
frame stays at 135 bytes. The existing 17-byte command diagnostic uses reserved
operations 9–23 with outcome 3 for the 15 stop reasons. Its last 16 bits carry
the age in milliseconds, with 65535 meaning the original stop timestamp is
unavailable. Bench shared state adds a provisional-range flag, a four-bit
reason, and a wrapping 32-bit stop timestamp.

The current loopback Mosquitto run held each turn for 2.5 s, verified zero
targets on release, and distinguished a range stop from both stale telemetry
and broker loss. See `telemetry_gui/manual-integration-results.json`.
