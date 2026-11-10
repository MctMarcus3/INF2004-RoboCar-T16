# Run CSC16 from a fresh GitHub clone

Current automatic-scan, calibration, command-feedback and 128-byte protocol instructions: [Auto scan and calibration guide](docs/AUTO_SCAN_AND_CALIBRATION.md).

Latest dashboard/width changes, tested layout sizes and sensor limitations:
[GUI refresh guide](docs/GUI_REFRESH_20261028.md).

The GUI is now **inside this repository** in `telemetry_gui/`. The shared codec,
kernel/application sources, build/test tools, configuration examples, test
evidence and both ready-to-flash images are included. No sibling workspace
folder is required. Local passwords, saved profiles, virtual environments,
compiler installations and third-party SDK checkouts are excluded from Git.

## Windows: open the GUI and broker

1. Install Python 3.12 with pip if needed. This is the interpreter version used
   for the desktop checks. Install Mosquitto for Windows if this computer will
   host the broker; the helper looks in `C:\Program Files\mosquitto\mosquitto.exe`.
2. For this repair, use branch **fix/verified-motor-firmware**, or download its ZIP and extract it.
   Open that checkout in File Explorer.
3. Open `telemetry_gui` and double-click **setup_dashboard.cmd** once. It creates
   an ignored `.venv` and installs the pinned `requirements.txt` dependencies.
   Installation needs internet access. Other platforms can use Python's `venv`
   and `python -m pip install -r requirements.txt` directly.
4. Double-click **run_broker.cmd** on the broker laptop. Enter its connected
   Wi-Fi adapter's IPv4 address from `ipconfig`. Keep the broker window open.
   The helper runs an anonymous development listener on that specific address;
   it does not alter Windows services, firewall rules or permanent script policy.
   Use existing broker authentication/ACLs where required.
5. Double-click the repository-root **run_dashboard.cmd**, or the one inside
   this checkout's `telemetry_gui`. The repository-root `dashboard.py` also
   launches this same GUI. Close any dashboard from an older checkout first.
   In this workspace the repair lives under `Embeded_project\INF2004-RoboCar`;
   the old launcher under `Embedded_project_codex` still targets the older copy.
   Load your existing PC profile from its previous folder; saved credentials
   and the Pico's durable network settings do not need replacing.
6. Enter the broker's LAN address, port and required MQTT authentication. Default
   topics are `robot/telemetry`, `robot/heartbeat`, `robot/command`. Enter Wi-Fi
   credentials in the masked GUI fields for USB provisioning; never put real
   passwords in tracked files.
7. Follow [the integrated setup guide](docs/INTEGRATED_SYSTEM.md) for COM-port
   Apply/Save, heartbeat checks and switching to the professor's broker.

PC profiles are ignored regardless of their JSON filename. Optional Windows
password sidecars are also ignored. Only example configuration and public test
result JSON files are tracked in `telemetry_gui`. Do not commit a Python `.venv`.

The Pico supports Open/WPA2-personal Wi-Fi and MQTT TCP, not enterprise Wi-Fi,
captive portals or embedded MQTT TLS. Clients must be able to reach the broker.
Changing supported broker/network settings requires no rebuild.

## Firmware included in Git

| File | Purpose |
|---|---|
| `firmware/robocar_full_system.uf2` | All five subsystems and autonomous coordination; assessment MQTT diagnostic-only |
| `firmware/robocar_mqtt_bench.uf2` | Sensing and telemetry with dashboard manual enable for bench tests. GP21 stops on the robot. |
| `firmware/robocar_line_follow_test.uf2` | Separate local GP20 line test: one short run per boot; no ultrasonic obstacle protection |

To test line following independently while sonar echoes fail, use the
[five-second local line-test guide](docs/LINE_FOLLOW_TEST.md). The dashboard
labels this image explicitly. Its buttons are local GP20/GP21, not MQTT arrows.

After that short test, use the existing full-system image to test range stopping
alongside line following. Follow the [combined line/ultrasonic guide](docs/LINE_AND_ULTRASONIC_TEST.md)
with wheels raised first: full-system uses normal autonomous settings and has no
five-second run limit.

Latest obstacle workflow: after the verified wheel stop, perform exactly
**30°, 60°, 90°, 120°, 150°**, recenter and remain stopped for inspection.
See [the coarse obstacle scan guide](docs/OBSTACLE_COARSE_SCAN.md).

The matching `_v2.uf2` files are verified identical aliases. Use the canonical
bench filename above for initial testing. The latest physical mapping is left
motor M2/GP10–11 with encoder GP0–1, and right M1/GP8–9 with encoder GP26–27.

Both boot disarmed with sonar acquisition enabled for this robot's confirmed
wiring. The repeated hardware-confirmation checkbox is removed; software does
not measure the ECHO voltage. Flash manually through BOOTSEL/RPI-RP2. Keep wheels raised
for initial tests. [Bench instructions](docs/MQTT_MANUAL_TEST.md) explain the
controls and software lease. Actual motion/PID/sensor accuracy remains hardware
work; a populated GUI does not prove safe autonomous operation.

Both manifests in `validation` record binary/source hashes and the different
linked command scopes. Source checks normalize CRLF to LF so Git's checkout line
endings do not cause false mismatches; firmware hashes use the exact bytes.
Verify committed files without third-party dependencies:

```powershell
python tools/check_release.py
```

## Rebuild or test

Rebuilding is optional when using the included UF2 files. It needs an ARM
`arm-none-eabi-gcc` toolchain, MSYS2 with make/g++ and Pico SDK 2.3.1 with
`lib/tinyusb`, `lib/cyw43-driver` and `lib/lwip` initialized. External tools are
not vendored into Git. Build-helper path parameters allow other installations;
the full image needs no populated local credential header.

From the repository root:

```powershell
.\tools\build_full_system.ps1 -Publish
.\tools\build_full_system.ps1 -ManualTest -Publish
.\tools\test_full_system.ps1
```

If PowerShell blocks a helper, invoke it for that process only:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\tools\build_full_system.ps1
```

Build outputs go in `build_make`; committed flash copies are in `firmware`.
When deliberately updating a committed image, use `-Publish` to verify the
ELF/UF2/source match and refresh both filenames plus the matching manifest.
Run `check_release.py` after both profiles are published. No build flashes a Pico.

Tests and hardware limitations are in [validation/README.md](validation/README.md).
`python tools/package_release.py` creates an archive of this standalone layout;
generated archives are ignored.


For the updated build/readiness messages, manual button unlock steps and stopped
ultrasonic scan workflow, see [GUI controls and scan testing](docs/GUI_CONTROL_AND_SCAN.md).

### Robot moves briefly and then stops

Use `firmware/robocar_full_system.uf2` for autonomous line following. The manual
bench image is for GUI driving. **Local start readiness** now distinguishes these
two modes; disabled manual buttons are expected with autonomous firmware.

If **Range readout status** says **INVALID SAMPLE**, an amber distance is a held
earlier reading, not current clearance. Invalid forward echoes stop autonomous
motion; MQTT can remain connected throughout. `FAULT_NO_ECHO` (fault bit 3, value
8) reports repeated failed pings. A stopped snapshot alone cannot prove which
condition first caused the stop: capture logs before pressing GP20 as well.

1. Press local GP21 to disarm and turn Auto scan OFF. Leave the sensor pointing
   straight ahead. Keep the robot stopped for this check.
2. Place a broad, flat box face 40–60 cm directly in front of the sensor, roughly
   perpendicular to its beam. Check that **Range readout status** remains
   **RECEIVING** and the displayed distance agrees approximately.
3. If it remains invalid, switch robot power off before checking the sensor's
   power, ground, TRIG GP16 and protected 3.3 V ECHO GP17 connections. Software
   cannot establish electrical integrity, mounting alignment or echo strength.
4. If readings are stable while stopped but fail as motors start, collect logs
   across that transition; motor/servo power disturbance and loose connections
   need physical checks. Do not bypass the range-validity stop to keep moving.
5. Both IR sensors showing WHITE means the line is currently lost. Check their
   response over black and white surfaces before another line-follow test.

The 3 November supplied log covered 15.6 seconds after disarming: all 14 logged
forward pings timed out, all 13 sonar snapshots had invalid range, and 16 of 20
navigation health records reported `FAULT_NO_ECHO`. It did not include the
running-to-stopped transition. This is hardware-run evidence of echo failure,
not proof of its electrical cause or a successful navigation test.


For the28 October top-down obstacle view, sensor log filters/exports, IMU fixes
and always-visible manual MQTT panel, see [the updated sensor/debug guide](docs/SENSOR_DEBUG_AND_VISUALIZATION.md).
