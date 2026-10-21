> Marcus merge update: read MERGE_README.md first for current task layout, GPIO conflict handling and validation limits.

# Buddy 4 Tribunal integration

Source base: the supplied source ZIP plus your exact reviewed local diff.
The local motor PD controller (BASE_SPEED 32, KP 14, KD 10) is preserved; the
earlier IMU task is replaced by the new acquisition/reporting implementation.
This is a full source tree plus a safe change-set installer, not a prebuilt UF2.

## Put this on a new branch of your existing checkout

1. Extract the ZIP. The top-level folder is `INF2004-RoboCar-buddy4-localfix`.
2. In the VS Code terminal or Terminal, run:

```bash
bash "$HOME/Downloads/INF2004-RoboCar-buddy4-localfix/tools/apply_buddy4_branch.sh" \
  "$HOME/Downloads/INF2004-RoboCar-local" --push
```

This creates `gavin-imu-tribunal-integration` from your current local commit,
checks overlapping files against the reviewed versions, saves your two local
edits on a timestamped backup branch, copies only this change set, runs host
tests, commits, and pushes the new integration branch. It does not
change `gavin-imu`, force-push, delete files or copy over local credentials.
Unreviewed local changes, conflicting newer files or an existing integration
branch cause it to stop. Only the reviewed .gitignore/app_main.c edits are
automatically checkpointed. If tests fail after copying, the edits remain visible on the new branch;
it does not silently roll them back or push them. A network/authentication
failure may stop the push; the local branch/commit remains available.

Then open/work in your existing repo:

```bash
cd "$HOME/Downloads/INF2004-RoboCar-local"
git status
git log -1 --oneline
```

## Local configuration and target build

Keep existing local settings. Only copy an example when its local counterpart
is missing. In particular, this change adds `config/mqtt_broker.h`:

```bash
cd "$HOME/Downloads/INF2004-RoboCar-local"
test -f config/wifi_credentials.h || cp config/wifi_credentials.example.h config/wifi_credentials.h
test -f config/mqtt_broker.h || cp config/mqtt_broker.example.h config/mqtt_broker.h
test -f config/udp_test_config.h || cp config/udp_test_config.example.h config/udp_test_config.h
test -f config/tcp_test_config.h || cp config/tcp_test_config.example.h config/tcp_test_config.h
open -a TextEdit config/mqtt_broker.h
```

Set your broker PC's real LAN address and change `ROBOT_MQTT_BROKER_SET` to 1.
Do not use `127.0.0.1` for a broker running on your PC. The Wi-Fi, UDP and TCP
files have their own enable guards and settings; configure those locally too
if new. They remain ignored by Git. The existing port's `WIFI_TCP=1` profile
requires the DNS/UDP prerequisites; this integration retains that profile.

```bash
bash tools/test_buddy4.sh
bash tools/build_buddy4.sh
```

The second command uses `$PICO_SDK_PATH`, or `$HOME/pico/pico-sdk`, and produces
a profile-named UF2 in `build_make/`. You still need the course ARM toolchain
and SDK dependencies installed on your Mac. No firmware image is bundled:
a full ARM link and hardware execution were not available during preparation.

## First hardware run

Leave the car flat and still, with the sensor rigidly mounted. The task takes
200 calibration samples, then requires three successful processing samples.
The motor task remains stopped until that startup gate succeeds. Failed
initialization/calibration retries every second and keeps the startup gate
closed. The original MQTT start command and network interlocks remain in
place; this change does not claim navigation independence from Wi-Fi.

Serial: `ls /dev/cu.usbmodem*`, then `screen -L /dev/cu.usbmodemYOURPORT 115200`.
macOS's older screen saves `screenlog.0` in the current directory; it does not
support `-Logfile`. Exit from another Terminal using `screen -ls` followed by
`screen -S SESSION_ID -X quit`.

Every 500 ms, integer diagnostics print pitch/roll/heading in centidegrees
(divide by 100), turn rate in tenths of degree/s (divide by 10), acceleration
in milli-g (divide by 1000), and height in mm. State 0 idle / 1 climbing /
2 descending. `flags & 1` must be nonzero for a currently usable report.
Height remains experimental even when that software-validity bit is set.

## PC binary decoder

Existing robot JSON/command topics are retained. This integration adds
`robocar/imu` with an eight-byte versioned IMU payload; it is NOT the team's
final whole-robot eight-byte frame.

```bash
python3 tools/decode_imu.py --hex '0178830012340000'
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install paho-mqtt
python3 tools/decode_imu.py --broker YOUR_BROKER_PC_LAN_IP
```

The one-byte measurement field uses 2 hump bits and 6 pitch bits. Candidate
pitch coverage is -90 to +90 degrees at 3-degree steps (rounding error at most
1.5 degrees). Unavailable and out-of-range values have explicit codes. Internal
detection still uses full float pitch; a displayed 3-degree quantized pitch
can therefore accompany a climbing state whose internal threshold is 4 degrees.
Do not describe 3-degree encoding resolution as measured sensor accuracy.

Read `docs/BUDDY4_IMPLEMENTATION.md` for interfaces, tests and limitations.
