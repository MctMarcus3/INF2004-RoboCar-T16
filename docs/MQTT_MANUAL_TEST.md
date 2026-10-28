# GUI movement over MQTT: separate bench firmware

Current automatic-scan, calibration, command-feedback and 128-byte protocol instructions: [Auto scan and calibration guide](AUTO_SCAN_AND_CALIBRATION.md).

Added at the user's request on 27 October 2026. The GUI publishes binary commands
to the configured command topic; the Pico receives them through its existing
radio-owner/queue/task path. The motor task remains the sole motor driver owner.

There are two images:

| Image | GP20 behaviour | MQTT driving |
|---|---|---|
| `firmware/robocar_full_system.uf2` | Requests autonomous mission start | Disabled; assessment diagnostics/configuration only |
| `firmware/robocar_mqtt_bench.uf2` | Locally enables a manual test session | Optional START, hold Forward/Backward/Left/Right, HOLD and STOP |

The bench image runs the integrated sensing/telemetry tasks but uses GP20 for
manual testing. It does not start the autonomous mission. Week 6 FR8 prohibits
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
5. Wait for level/stationary IMU calibration and valid encoders. Forward sensing
   must be fresh with **more than 25 cm clearance**, including reverse/turn
   tests. The earlier 6 cm reading prevents enabling movement; no gate is bypassed.
6. Use the always-visible **Manual MQTT bench controls** panel. Press
   **GP20 on the robot**. Fresh local readiness grants 15 seconds to click START / ENABLE.
7. Click **START / ENABLE** (this also enables the PC session checkbox). Wait for **MANUAL ARMED** acknowledgement.
   START enables the manual session; it does not itself drive or start autonomy.
8. Hold one direction button. The request is a **5 cm/s wheel-speed target**,
   with a 25% PWM output ceiling. Actual speed, direction and stopping still need
   hardware verification and tuning. Release returns to zero target.
9. **STOP / disarm** ends the session. **GP21** provides the local stop. A stop,
   timeout or fault requires local GP20 permission again before another ARM.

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
accepted. Speeds/directions are fixed; LEFT reverses the left wheel and advances
the right wheel, and RIGHT does the opposite. Bench state adds three navigation
codes9..11 (ready, armed, driving) within the existing four-bit field. Full
the original telemetry prefix remains **105 bytes**; the current feature frame is **128 bytes**; the updated GUI interprets these reserved codes.

The GUI renews HOLD/direction at its nominal 100 ms tick. ARM/movement must arrive
before the **500 ms issue-time deadline**; the lease is not extended from a late
packet's receipt time. Wrong boot, stale/future issue time, duplicate sequence,
malformed fields, missing local permission, link loss, stale range/control data,
invalid encoders, disabled sonar acquisition and Safety faults cannot grant
motion. Motor output rechecks live manual permission under the state mutex.
The 500 ms deadline is a software limit plus scheduling/actuator response; physical
stop latency and braking distance remain unmeasured.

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
sends only zero-speed HOLD while waiting for a successful ARM state acknowledgement;
HOLD cannot arm an unarmed robot or bypass local permission. A matching firmware
rejection or a one-second acknowledgement timeout is shown persistently. Disabled
START styling is explicitly grey. See [ARM timing repair](MANUAL_ARM_TIMING_REPAIR.md)
for evidence and the next manual-flash test. The500ms sender-based lease and all
sensor/local-stop checks are retained.
