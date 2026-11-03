# CSC16 integrated robot: flash, configure and verify

Current software integration: 27 October 2026. This is the active application
guide. The existing kernel qualification notes and older buddy bench reports
describe earlier configurations, not verification of this integrated robot.

An optional [MQTT manual-test build](MQTT_MANUAL_TEST.md) now adds GUI movement
buttons for bench checks. It uses `robocar_mqtt_bench.uf2`; the default image
below keeps assessment MQTT diagnostic-only. The GUI must be restarted after
updating its source to show the new tab.

The full image starts all five buddies and coordination/safety tasks in C on
µT-Kernel SMP. It starts **DISARMED**, with motor commands zero and ultrasonic
triggering disabled. It does not automatically run after flashing. The desktop
viewer is a native PySide6 window. MQTT provides diagnostics/configuration;
there are no network driving or arming commands.

## Files to use

Paths relative to the Git repository checkout:

| Item | Location |
|---|---|
| Firmware source | `app_program/` plus the kernel/drivers in this repository |
| Full native firmware to flash | `firmware/robocar_full_system.uf2` (committed copy); build output also in `build_make/` |
| Matching ELF and linker map | Local `build_make/`, `robocar_full_system.elf` / `.map`; not committed |
| Windowed GUI | `telemetry_gui/run_dashboard.cmd` |
| Laptop broker helper | `telemetry_gui/start_local_broker.ps1` |
| GUI/provisioning details | `telemetry_gui/README.md` |
| Exact binary/build evidence | `validation/firmware_manifest.json` |
| Requirement status | [REQUIREMENT_TRACEABILITY.md](REQUIREMENT_TRACEABILITY.md) |
| Representation and measured sizes | [MINIMUM_BITS.md](MINIMUM_BITS.md) |
| Binary schema | [MQTT_PROTOCOL.md](MQTT_PROTOCOL.md) |

This UF2 contains the C application, kernel, radio support and all buddies. You
do not flash five separate programs or install MicroPython first. Old bench
UF2 files in other folders are not substitutes for this image.

## 1. Flash manually

1. Raise the wheels clear of the table. USB can power the Robo Pico motor/servo
   supply as well as the microcontroller. Do not press the board's motor test
   buttons: those directly drive motors.
2. Disconnect USB and external robot power. Identify **BOOTSEL on the small
   green Pico W**, beside its micro-USB socket. The Robo Pico reset and GP20/GP21
   buttons are different buttons.
3. Use a USB **data** cable in the Pico W's micro-USB socket, not the powerbank's
   USB-A socket. With BOOTSEL held, connect to the laptop and provide board power
   with the Robo Pico power switch ON. Release BOOTSEL when **RPI-RP2** appears.
   If another supply kept the Pico running, fully remove power and repeat.
4. Open the `firmware` folder above and copy **robocar_full_system.uf2** onto
   **RPI-RP2**. Your earlier screenshot showed `RPI-RP2 (E:)`; verify the label
   because Windows can assign another letter.
5. Wait for copying to finish. The drive disappearing is normal: the Pico
   restarts into the program. It should then expose a normal USB serial COM port.
   BOOTSEL storage mode itself has no application COM port.
6. Keep the car level and still during IMU calibration. Sonar acquisition enables
   at boot for the wiring you have confirmed; motors remain disarmed.

The official Raspberry Pi [BOOTSEL/UF2 instructions](https://www.raspberrypi.com/documentation/microcontrollers/pico-series.html)
describe the same mass-storage programming mechanism. This project supplies its
own C UF2. **Nothing in this integration has copied a file to your Pico.**

## 2. Run the laptop MQTT broker

The laptop hosts the broker; the Pico and GUI connect to it separately. For
home testing, connect the laptop to a 2.4 GHz-capable home network. The Pico
supports Open or WPA2 personal Wi-Fi. WPA enterprise logins, captive portals,
client-isolated campus networks and embedded MQTT TLS are not implemented.

Mosquitto is already installed on this laptop. Open PowerShell:

```powershell
Set-Location 'C:\SIT School Stuff\Tri_5\Embeded Systems\Embedded_project_codex\source_code\INF2004-RoboCar\telemetry_gui'
ipconfig
```

Find the **IPv4 address of the connected Wi-Fi adapter**. Do not use a VPN,
virtual adapter, disconnected Ethernet address or `127.0.0.1` for the Pico.
The Wi-Fi address observed during development was `192.168.18.73`; recheck it.
Start the broker with the actual address, for example:

```powershell
.\start_local_broker.ps1 -BindAddress 192.168.18.73 -Port 1883
```

Keep that window open. Ctrl+C stops this instance. The helper binds that
specific interface, permits anonymous development access and does not change
Windows services or firewall settings. If port 1883 is occupied, use the existing
broker or select another free port and update both clients. To use broker
authentication, pass `-PasswordFile` with an existing Mosquitto password file.
For syntax/behaviour see the official [Mosquitto configuration reference](https://mosquitto.org/man/mosquitto-conf-5.html).

If Windows blocks incoming traffic, permit the selected Mosquitto executable/TCP
port on the appropriate private network profile. Do not disable the firewall.
A laptop client connecting successfully is insufficient proof that the Pico can
reach the listener: check changing **PICO W** telemetry and heartbeat too.

## 3. Open the GUI and configure the robot

Double-click `telemetry_gui/run_dashboard.cmd`. The prepared local virtual
environment has PySide6, Paho MQTT and pyserial installed. On a fresh laptop,
install dependencies using that folder's README first.

In **Connection profile**, enter:

- Broker host: the broker laptop's Wi-Fi LAN IPv4 address; port: usually 1883.
- MQTT username/password if required by that broker; leave both empty for the
  anonymous development helper.
- Robot Wi-Fi SSID, WPA2 personal security and Wi-Fi password.
- Matching topics; the initial example uses `robot/telemetry`, `robot/heartbeat`
  and `robot/command`. These must be three distinct literal topic names.

The profile accepts SSID up to 32 ASCII bytes; broker host 127; usernames and
passwords 63; each topic 47. Unicode Wi-Fi credentials are not supported by the
current provisioning validator. The GUI's verified TLS option is PC-only and
cannot be applied to this TCP-only robot firmware.

1. Open **Robot USB setup** and select the normal robot COM port. Close Thonny,
   VS Code serial monitors or other programs holding that port.
2. Click **Apply to robot · RAM**. `ROBOCFG OK RAM` confirms that the Pico accepted
   a valid profile. It does not confirm Wi-Fi association or MQTT authentication.
3. While disarmed and stopped, click **Save on robot**. Wait for
   `ROBOSAVE OK SAVED`. An ERROR is a failed save, not a success notification;
   check stopped state, wait for startup and retry.
4. Click **Connect to broker**. Check the PC broker indicator and independently
   check robot heartbeat ONLINE, changing data and **PICO W · LIVE DATA**.
   A **SIMULATOR** banner indicates synthetic test data.

Settings behaviour:

| Action | Survives restart? |
|---|---|
| Apply Wi-Fi/broker profile to RAM | No; an older saved profile returns after restart |
| Save on robot, acknowledged SAVED | Yes; all accepted network fields including credentials |
| Save PC profile JSON | Addresses, SSID, usernames/topics; passwords excluded |
| Explicit Windows Remember checkbox when saving PC profile | Passwords restored from a Windows DPAPI-protected sidecar on this account |
| MQTT telemetry-rate and barcode-map diagnostics | RAM only; defaults return after robot restart |
| Sonar acquisition enable | Enabled at each boot; local USB disable/enable overrides are session-only |

Robot storage uses two reserved flash sectors with generation and CRC checks.
Only explicit stopped/disarmed saves write flash; identical saves avoid wear.
The inactive slot is replaced so an interrupted write can retain the old valid
profile. This recovery algorithm is host-tested; actual on-device save/reboot
and power-loss behaviour still needs testing. Device flash is not encrypted.

## 4. Switch to school or the professor's broker

**No firmware rebuild or reflash is needed for supported Wi-Fi/broker settings.**
Use the local STOP button, edit/load a new PC profile, enter the new Wi-Fi and
broker details, Apply over USB and Save on robot. Reconnect the GUI to that
broker. If only the broker's IP changes, the Wi-Fi fields can stay the same.

The professor can run Mosquitto on their laptop while you run the GUI on yours.
Both clients must reach the professor's listener and use the agreed port,
credentials and topics. This is profile-based setup, not automatic discovery.
Ask ahead about TCP/TLS policy and a mutually reachable network. If school Wi-Fi
isolates devices or uses enterprise login, use an allowed lab router or mutually
reachable hotspot instead. Changing networks can change laptop IP addresses.

## 5. Configured wiring and first motion

You have confirmed the robot's ultrasonic hardware and requested removal of the
repeated confirmation. Sonar acquisition now enables at boot. This records your
configuration decision; software does not measure ECHO voltage or verify cable
continuity. Keep ECHO within Pico-safe 3.3 V levels and power off before changing
wiring. The firmware still boots disarmed and requires fresh valid sensors.

The final documented assignment below is implemented. Photos show the hardware
but do not establish continuity/polarity for every cable. Use GPIO numbers, not
physical header pin numbers.

| Function | GPIO / resource |
|---|---|
| Left/right line sensors | GP2 / GP6, black-high provisional polarity |
| Barcode IR | GP7 |
| Left motor A/B; right motor A/B | GP10/11 (M2, PWM5); GP8/9 (M1, PWM4) |
| Left encoder A/B; right A/B | GP0/1; GP26/27 |
| IMU LSM303DLHC | I2C0 GP4 SDA / GP5 SCL |
| Servo | GP12, PWM slice 6; retained -10° alignment offset |
| Ultrasonic TRIG / ECHO | GP16 / GP17, acquisition enabled at boot |
| OLED | I2C1 GP14 SDA / GP15 SCL |
| Local START / STOP buttons | GP20 / GP21, active-low |
| Robo Pico NeoPixel | GP18 reserved; **do not move TRIG to GP18** |

Encoder/barcode/sonar edges share one GPIO interrupt owner. OLED and IMU use
different I2C controllers; motor/servo PWM slices do not conflict. USB console
is used because GP0/GP1 are encoders. Historical kernel examples using a GP16
test LED and UART0 wiring are incompatible with this robot assignment.

The repeated USB confirmation button has been removed. The legacy local USB
`ROBOSONAR 0` disables acquisition and stops the mission; `ROBOSONAR 1` re-enables
it without starting movement. These overrides reset to the enabled boot default
after restart. Start is refused
until application, IMU calibration, encoder feedback, fresh line/range/navigation
and forward clearance gates pass. **GP20 starts; GP21 stops.** Start/stop are
local controls; use lifted wheels and low-speed trials before track tests.

Calibrate/verify before full autonomous operation:

1. Wheel polarity and counts over a measured metre. Retained calibration values
   are 9397 left / 10300 right counts/metre after the 2 November wheel swap;
   they are not newly measured here.
   Measure track width (currently 145 mm) and body envelope (160 mm provisional).
2. Tune independent wheel PID loops under battery/load conditions, then verify
   encoder-based distance and turn accuracy and line-loss stopping/reacquisition.
3. Check IR polarity, 18 mm line behaviour, barcode sampling height and Code39
   narrow/wide widths with the supplied A/Z sheets. Both-black plus a barcode is
   a junction candidate; two digital sensors do not prove branch geometry.
4. Verify IMU mounting, level calibration, pitch sign when nose rises, forward
   odometry sign, heading/turn direction, collision thresholds and measured hump
   heights. Geometry uses pitch + encoder path at approximately 50–60 ms
   odometry intervals with 100 Hz IMU samples. It remains an experimental estimate.
5. Measure servo centre, range accuracy, coarse/fine scan duration and clearance.
   Apparent obstacle width is an acoustic chord; `width_valid` stays false until
   calibration supports physical width. Side ranges are projected laterally for
   conservative clearance, but beam/reflection uncertainty remains.
6. Measure task periods/jitter, local STOP latency, I2C/encoder fault stopping,
   stack high-water and full heap use under scanning/network load. Disconnect
   Wi-Fi/broker/GUI during a safe trial to confirm autonomy continues.

## Build and reproduce software verification

Installed build used ARM GCC 15.2.1, Pico SDK 2.3.1 and MSYS make. From the
firmware repository root:

```powershell
.\tools\build_full_system.ps1
python .\tools\verify_firmware.py
```

The helper selects `SMP=1 CONSOLE=usb_cdc WIFI=cyw43 WIFI_JOIN=1 WIFI_NETIF=1
WIFI_DHCP=1 WIFI_DNS=1 WIFI_UDP=0 WIFI_TCP=0 BUDDY1=1
EXE_FILE=robocar_full_system`. `BUDDY1=1` enables lwIP TCP/MQTT; `WIFI_TCP=0`
disables the legacy TCP echo demo. Default bench flags are zero. Existing local
credential headers are preserved but the full profile uses USB/flash settings.

For the Windows host suite with the installed dependencies:

```powershell
.\tools\test_full_system.ps1
```

The runner writes `validation/host-tests.json`. Real local broker/Qt/simulator
results are in `telemetry_gui/integration-results.json`; reproduce with that
folder's `integration_test.py`. A native synthetic-data screenshot is
`telemetry_gui/dashboard-integrated-preview.png`.

`verify_firmware.py` checks all subsystem symbols, the strong application entry,
RP2040 UF2 block structure, byte-for-byte ELF agreement, reserved flash bounds,
and SRAM placement of flash-critical routines. It records SHA256 and measured
ELF section sizes. Newlib syscall-stub warnings and an RWX segment warning occur
in this build: RAM contains intentionally executable flash-save routines. A
successful build/link does not prove peripheral timing or physical operation.

Read the traceability and representation reports for exact tested scope. No
physical robot, Wi-Fi association, USB configuration, PID tuning, sensor accuracy
or complete track run has been verified by this software-only integration.


For the28 October top-down obstacle view, sensor log filters/exports, IMU fixes
and always-visible manual MQTT panel, see [the updated sensor/debug guide](SENSOR_DEBUG_AND_VISUALIZATION.md).
