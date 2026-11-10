> **Stage 3:** after fine acquisition, the Ultrasonic tab now shows surface location, conditional acoustic width, edge brackets and limitations. [Manual test guide](../docs/STAGE3_OBSTACLE_PROFILING.md).

# CSC16 native telemetry dashboard

Current two-stage scan: [Coarse and fine scan](../docs/TWO_STAGE_SCAN.md). Automatic-scan, calibration and command-feedback instructions: [Auto scan and calibration guide](../docs/AUTO_SCAN_AND_CALIBRATION.md).

This is Buddy 1's windowed viewer for the integrated C/µT-Kernel firmware. It
uses the same compact binary codec as the firmware repository. The broker runs
on a laptop; the Pico and this dashboard are separate MQTT clients.

It provides Wi-Fi/broker profiles, USB setup, independent broker and robot
heartbeat status, all five buddies' telemetry, an ultrasonic scan plot and
diagnostic/configuration commands. The default assessment firmware has no MQTT
driving. The persistent **Manual MQTT controls** panel works only with the separate
`robocar_mqtt_bench.uf2`, an explicit dashboard enable and fresh safety inputs. See
`../docs/MQTT_MANUAL_TEST.md` for flashing, controls,
software evidence and unverified physical behaviour. Close/reopen the GUI after
an update. No real robot motion was tested during development of this panel.

The latest layout uses Overview, Ultrasonic, IMU / terrain, Debug logs, and
Connection / USB pages, with manual controls always visible. In Ultrasonic,
estimated object width is an uncalibrated edge-angle/flat-face estimate;
observed return span and unavailable calibrated physical width are shown
separately. Requested angles have no physical servo feedback. Sonar acquisition
starts enabled on reboot for operator-confirmed wiring; repeated hardware
confirmation is removed. See [the latest changes and testing limits](../docs/GUI_REFRESH_20261028.md).

Manual controls are now a cross-shaped button pad with START / ENABLE and a red
central STOP. Hold an arrow to move; release stops. The adjacent status explains
any lock and confirms returned motor targets. IMU numbers retain marked last-valid
values for up to three seconds, with separate validity/age, to avoid flickering
into long error text. Wheel/IR/range readouts use the same bounded display policy;
held values never satisfy control freshness. The pad shows last reported range
and packet age (500 ms manual freshness limit) beside any lock reason.
Forward and turning use a separate 15 cm close-range stop in the bench image.
Stopped scans show queued/acquiring/completed/rejected/timeout feedback; a failed
request is never automatically retried. The calibration menu opens sensor-specific
steps with ten-reading range comparisons, manual wheel trials, IR surface checks
and explicit report export. Physical hardware adjustments remain guided checks.
Sonar point IDs, angle/range annotations and sampled edge
brackets improve readability; only supported fresh profiles show a width estimate.

## Start the dashboard

Open PowerShell in this folder:

```powershell
.\.venv\Scripts\python.exe dashboard.py
```

You can also double-click **run_dashboard.cmd**. The repository-root dashboard.py
launches this same native viewer.

On a fresh PC:

```powershell
py -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe dashboard.py
```

This folder belongs inside the Git repository, beside **app_program** and **docs**.
The shared schema is owned by **../robot_protocol.py**. Do not maintain a different
wire layout in the GUI.

On Windows, double-click **setup_dashboard.cmd** once to install the pinned
requirements. Double-click **run_dashboard.cmd** to open the viewer.
**run_broker.cmd** asks for the laptop's Wi-Fi IPv4 address and runs the broker
helper without changing the permanent PowerShell execution policy.

## First real Pico connection

1. Connect the laptop and Pico to a mutually reachable network. The Pico needs
   2.4 GHz Wi-Fi with Open or WPA2-personal authentication. Enterprise logins,
   captive portals and networks that isolate clients are not implemented.
2. Find the laptop's Wi-Fi IPv4 address with **ipconfig**. It can change when
   moving networks or restarting a router.
3. Start Mosquitto on that address using the helper below, or use an already
   configured broker. Do not start a second broker on an occupied port.
4. In **Connection profile**, enter the broker LAN address/port, any MQTT
   username/password, robot Wi-Fi SSID/password, and the three topics.
5. Save a PC profile if useful. It stores addresses, usernames, topics and SSID,
   but never either password.
   To restore passwords on this Windows account, explicitly select **Remember
   passwords on this Windows account** before saving. They are protected in a
   separate Windows-DPAPI-encrypted .secrets file, never in the public JSON.
6. After flashing the integrated firmware, open **Robot USB setup**. Select its
   normal COM port, close other serial monitors, and click **Apply to robot • RAM**.
7. **ROBOCFG OK RAM** confirms validated configuration acceptance. It does not
   confirm Wi-Fi association, broker authentication or connection.
8. With the robot disarmed and motors stopped, click **Save on robot**.
   **ROBOSAVE OK SAVED** confirms durable storage. The device then restores the
   accepted profile, including credentials, after a restart.
9. Click **Connect to broker**. Verify **PICO W • LIVE DATA**, heartbeat ONLINE
   and changing measurements. Broker connection alone does not prove Pico liveness.

The default **127.0.0.1** in config.example.json is for PC-only simulation.
Applying it to the Pico is deliberately rejected: it would refer to the Pico
itself. A robot profile needs the broker laptop's reachable LAN IPv4 address or
resolvable hostname.

### Start a local broker

Mosquitto is installed at C:\Program Files\mosquitto\mosquitto.exe on this PC.
For a PC-only simulator test, in another PowerShell window:

```powershell
.\start_local_broker.ps1
```

For real Pico traffic, use the laptop's actual Wi-Fi IPv4 address:

```powershell
.\start_local_broker.ps1 -BindAddress 192.168.1.100 -Port 1883
```

Replace that example address. The helper runs an anonymous development broker
only on the specified address, in the foreground. Ctrl+C stops it. It does not
change services or firewall rules. For authentication, supply an existing
Mosquitto password file with **-PasswordFile**. The broker operator must permit
the chosen inbound TCP port through the appropriate Windows network/firewall
profile; do not disable the firewall.

The PC supports verified TLS with a CA certificate. The current embedded adapter
supports MQTT TCP with optional username/password, not TLS. Applying a TLS
profile to the Pico is rejected rather than silently downgraded.

## Switch home, school or assessment brokers

Keep the same firmware:

1. Disarm the robot using its local stop control.
2. Disconnect the GUI from the old broker.
3. Load or edit the assessment profile: Wi-Fi SSID/security, broker address,
   port, username and agreed topic names. Enter passwords in the masked boxes.
4. Apply over USB, then **Save on robot** to retain settings after a restart.
5. Connect the GUI to the new broker and verify fresh Pico data and heartbeat.

Your professor's laptop can run the assessment broker while your laptop runs the
viewer. Both clients must reach that broker. Profiles do not automatically
discover brokers. Confirm the assessment network, authentication, topics and
TLS policy beforehand.

**Storage:** Apply affects RAM. Save requests two-slot CRC-checked flash storage
and is accepted only while disarmed/stopped. Credentials are stored in device
flash; resistance to physical flash readout is not promised. PC profile files
omit passwords. Optional PC password sidecars are protected for the current
Windows account and bound to the exact profile; changing the broker/SSID requires
entering passwords again. Do not share or commit .secrets files. Loading the saved
profile restores its protected passwords; start with **--config development.json**
to load it automatically. Unchecking Remember and saving removes its password
sidecar. The tools never log passwords or the complete provisioning line.

### Command-line USB setup

```powershell
.\.venv\Scripts\python.exe provision_robot.py --port COM5 --config development.json --save
```

Replace COM5 with the normal robot USB serial port. Required passwords are
read from process variables **ROBOT_WIFI_PASSWORD** and **ROBOT_MQTT_PASSWORD**,
then the profile's optional Windows-protected sidecar, or prompted invisibly.
Do not place real passwords in command arguments or shared profiles.

The bounded **ROBOCFG1** line hex-encodes printable ASCII fields. Hex is framing,
not encryption. Limits: SSID 32 bytes; Wi-Fi/MQTT passwords 63; broker host 127;
MQTT username 63; each distinct literal topic 47. Authentication is 0 for Open or
1 for WPA2 personal.

## Ultrasonic acquisition

The updated images enable sonar acquisition at boot for this robot's
operator-confirmed wiring. No hardware-confirmation checkbox or USB transaction
is required after restart. Measurements still need valid fresh echoes and the
motors remain disarmed. Software does not measure ECHO voltage or servo position.

The existing local USB **ROBOSONAR 0** command remains available for temporary
acquisition disable and motion disarm; **ROBOSONAR 1** re-enables acquisition.
These maintenance overrides last until restart. They are not MQTT drive commands.

## Understand the display

- **Broker** is this PC's MQTT connection. **Robot heartbeat** becomes OFFLINE
  after three seconds without a fresh heartbeat. When broker connectivity is
  absent, robot status is UNKNOWN.
- Binary packets carry version, boot session, sequence and a simulator-source
  bit. Retained traffic is ignored for liveness. Duplicates/old sequences cannot
  refresh it. Boot session changes count as reboots; retired sessions are rejected.
- Motion, line, IMU and range ages/validity are respected. Missing, uncalibrated,
  invalid or stale values show unavailable instead of numeric zero.
- Heights are estimates. A separate height-valid bit is required. The method
  distinguishes accelerometer integration from pitch plus encoder distance.
- The obstacle plot displays 13 acoustic returns from 30° to 150°. Invalid
  echoes are omitted. Apparent width is an uncalibrated acoustic chord, not
  verified physical width. Invalid/old profiles are grey.
- Speeds use cm/s, distances the displayed cm/mm units, and orientation degrees.
  Physical accuracy still requires calibration and trials.
- Commands are **REQUEST_STATUS**, stopped-only **REQUEST_SCAN**, and **SET_TELEMETRY_RATE** (100–10000 ms).
  Queuing a command is not an execution ACK; verify the resulting interval in
  telemetry or USB diagnostics.

Callbacks enqueue bounded events; Qt updates widgets on its main thread. The
queue holds 256 entries, payload limit is 512 bytes, and the packet log holds
200 blocks. Floods increment the queue-drop counter without unbounded growth.

## PC-only simulator and verification

Start the loopback broker, connect the GUI using config.example.json, then run:

```powershell
.\.venv\Scripts\python.exe simulator.py --config config.example.json
```

Synthetic packets carry a source bit. The viewer displays
**SIMULATOR • SYNTHETIC DATA**. These are not sensor test results. Use separate
topics or stop the simulator before connecting a real Pico.

```powershell
.\.venv\Scripts\python.exe -m unittest -v test_telemetry
.\.venv\Scripts\python.exe integration_test.py
```

The integration test starts two temporary loopback-only Mosquitto brokers on
free ports, including authentication. It exercises all-buddy binary telemetry,
profile/topic switching, rate configuration, malformed input, retained/duplicate
traffic, sensor invalidity/staleness, broker restart, robot-offline while the
broker stays online, reboot sessions and bounded queues.

It renders actual native Qt widgets to **dashboard-integrated-preview.png**.
**integration-results.json** records observed checks and wire sizes. The older
dashboard-preview.png is an archived image of the former JSON GUI. The current
feature protocol uses 135 telemetry bytes, 11 heartbeat bytes and 1–2 byte diagnostics.
Archived 128-byte revision-1 and 105-byte v3 snapshots remain viewable, with new feature controls disabled.

These PC tests do not verify Pico USB provisioning, device-flash recovery, actual
Wi-Fi/assessment-network access, motor timing, navigation, hump accuracy or
physical obstacle-width accuracy. Those require hardware.


For the updated build/readiness messages, manual button unlock steps and stopped
ultrasonic scan workflow, see [GUI controls and scan testing](../docs/GUI_CONTROL_AND_SCAN.md).


For the28 October top-down obstacle view, sensor log filters/exports, IMU fixes
and always-visible manual MQTT panel, see [the updated sensor/debug guide](../docs/SENSOR_DEBUG_AND_VISUALIZATION.md).
