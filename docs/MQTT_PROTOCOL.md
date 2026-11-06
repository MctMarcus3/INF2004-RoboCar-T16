> **Source revision 3:** full telemetry remains 1075 meaningful bits / 135 bytes. In scan/fine slots only, 401 is a typed repeated-no-return marker; 0 remains unknown/fault, 1–400 are centimetres, and 402–511 remain invalid. Forward distance never accepts 401. The updated decoder exposes zero for that slot plus `scan_no_return_mask` / `fine_no_return_mask`; it never reports 401 cm. Old feature revisions reject this marker. Heartbeat and commands are unchanged. [Open-space width](NO_BACKGROUND_WIDTH.md).

# Runtime MQTT and binary interface

Current automatic-scan, calibration, command-feedback and 128-byte protocol instructions: [Auto scan and calibration guide](AUTO_SCAN_AND_CALIBRATION.md).

This document describes the default assessment image. A separate, opt-in
[MQTT manual-test profile](MQTT_MANUAL_TEST.md) adds the user's requested driving
controls for bench work. The default image still rejects those commands.

The full-system build uses C under micro T-Kernel SMP. `buddy1_network.c` runs
inside the pinned CYW43 service on physical core 0. It is the sole owner of
lwIP, DNS and MQTT calls. `task_telemetry.c` prepares application snapshots and
handles USB configuration and decoded diagnostic commands. The TinyUSB task
only queues bounded bytes; no USB callback parses profiles or touches motors.

## Configuration and persistence

No real network credentials are compiled into the full-system firmware.
Provision over USB using the desktop GUI or `telemetry_gui/provision_robot.py`.
The USB command is `ROBOCFG1` followed by 10 space-separated fields:

`SSID_HEX WIFI_PASSWORD_HEX AUTH HOST_HEX PORT USER_HEX PASSWORD_HEX TELEMETRY_TOPIC_HEX HEARTBEAT_TOPIC_HEX COMMAND_TOPIC_HEX`

Strings are UTF-8 bytes encoded as hex; `-` means empty. AUTH is 0 for open Wi-Fi
or 1 for WPA2 Personal. PORT is decimal 1..65535. SSID is at most 32 bytes; Wi-Fi
and MQTT passwords and MQTT username at most 63 bytes; hostname at most 127
bytes; each distinct literal topic at most 47 bytes. Wildcard topics, embedded
zero/control bytes, loopback broker addresses and malformed/oversized lines are
rejected transactionally before replacing the active profile. An enterprise or
browser-login Wi-Fi network and MQTT TLS are not implemented by this adapter.

`ROBOCFG OK RAM` means validated settings are active in RAM, not that association
or broker authentication succeeded. `ROBOSAVE` explicitly commits those settings
to redundant CRC-protected flash slots while disarmed, returning
`ROBOSAVE OK SAVED` only after read-back verification. Saved profiles are validated
and loaded at boot. The GUI saves no passwords in its PC profile by default.

Sonar acquisition enables at boot for this robot's operator-confirmed wiring;
there is no repeated hardware-confirmation workflow. The legacy local USB
`ROBOSONAR 0` command still disables acquisition and disarms motion, while
`ROBOSONAR 1` re-enables acquisition within the compiled hardware configuration.
These session overrides are not saved and do not claim electrical verification.
MQTT cannot change acquisition enable. Assessment mission start/stop belong to
local GP20/GP21 buttons; the separate bench image retains its scoped manual path.

## MQTT behaviour

The default desktop profile uses `robot/telemetry`, `robot/heartbeat` and
`robot/command`; all three topics are configurable. Telemetry and online
heartbeat use QoS 0, retain false. The binary offline last will uses QoS 1 and
retain false. MQTT 3.1.1 over plain TCP supports optional username/password and
DNS hostnames. Keepalive is 15 seconds; the application connection attempt is
bounded to 5 seconds with 2-second retry backoff. Wi-Fi association/address
recovery remains in the radio owner context.

Telemetry defaults to 200 ms and can be configured from 100 to 10000 ms.
Heartbeat defaults to 1000 ms. These are requested intervals, not verified
end-to-end hardware timing measurements. Publication failure may drop a snapshot
rather than block motion/sensing. A prepared snapshot older than 1000 ms is not
republished with a misleading new sequence. Network failures never change the
mission start/stop state or motion permissions.

## Compact binary format

`robot_protocol.py` and `app_program/robot_wire_fields.def` define the ordered
LSB-first full-system fields. The current frame has **1022 meaningful
bits in128 bytes**, with two checked zero pad bits. It retains the840-bit v3 prefix and appends feature revision1. Raw PWM is deliberately
excluded from the full-system stream; measured/target speeds and encoder-derived
distance remain available. The archived 26-byte legacy telemetry decoder remains
for old log inspection only. The full build does not publish legacy frames.

Speed fields encode signed tenths of cm/s with an offset of 1000. Pitch and roll
use centidegrees with offsets of 9000/18000; heading is unsigned centidegrees;
turn rate uses tenths of a degree/second with an offset of 7200. Signed 32-bit
wheel distances are two's complement millimetres. Current height is millimetres
with an offset of 1000; last/maximum height are unsigned millimetres. Every
bounded field is checked against its valid range before encoding/after decoding.

Validity is explicit: encoder valid/calibrated, ultrasonic range_valid and age,
IMU flags and age, profile_valid/width_valid, line/motion/profile ages and the
separate height_valid/height_source fields. A zero numeric value alone must not
be interpreted as a healthy measurement. All hump-height estimates remain
experimental until tested against physical reference humps.

A dedicated source bit labels simulator versus Pico packets. A 32-bit boot
session and 16-bit publication sequence distinguish boots and packet loss. The
session mixes hardware oscillator bits and time; it is a liveness nonce, not an
authentication key. The 11-byte heartbeat carries 84 meaningful bits: version2,
source1, online1, session32, sequence16 and uptime32. Its top four padding bits
must be zero.

## Diagnostic commands

- REQUEST_STATUS: one byte `00` (opcode2 + diagnostic subcode1 + five zero padding bits).
- REQUEST_SCAN: one byte `04` (same opcode0, diagnostic subcode1). It requests a stopped-only servo scan; no motor movement. Accepted only with acquisition enabled, application ready, stopped motors, no motion request, and no active manual/autonomous session. A repeated request during scanning is ignored.
- SET_TELEMETRY_RATE: two bytes, opcode 1 in bits 1:0 and milliseconds minus 100
  in the following 14 bits; accepted range is 100..10000 ms.
- MAP: two bytes, opcode 2, Code39 symbol index6, action3 and five zero padding
  bits. Only the shared mapping table changes; it never directly actuates motion.

Opcode 3, noncanonical lengths, invalid ranges and nonzero reserved bits are
rejected. Binary zero bytes are retained using explicit payload lengths. The
inter-task command buffer has a 128-byte budget and maximum message size 2.

## Software evidence and limits

The cross-language golden full-system sample is128 bytes. An explicit
compact-JSON reference containing the same ordered raw field/value records is
2067 bytes, a 93.81% payload reduction. This is a
like-for-like representation comparison, not a measured historical firmware
traffic capture and not a comparison with the narrower old 26-byte frame.
MQTT/TCP headers and topic strings are additional transport overhead.

Host checks include a shared C/Python golden vector, every 16-bit diagnostic
word, every allowed publication period, 1000 randomized full-frame round trips,
bounded USB/profile parsing and overflow recovery, saved-profile boot load,
coherent concurrent snapshots and a mocked lwIP adapter state machine. The mock
checks callback ownership, binary last will, fragmentation, stale-snapshot
suppression, broker switching, obsolete DNS results and timeout/backoff. These
are software tests; real Pico Wi-Fi/authentication, USB provisioning, save/reboot,
network-outage timing and motion isolation still require hardware verification.


## Version 3 readiness and stopped scan extension (28 October 2026)

The original 816 field bits retain their offsets; version bits now identify 3.
The final 24 bits are manual_test_enabled1, start_blockers14, diagnostic_scan1,
scan_status3, scan_valid_rays4, apparent_width_available1. This makes 840 bits /
105 bytes in the base prefix. Both current images append the feature revision described in AUTO_SCAN_AND_CALIBRATION.md. The new GUI also reads
archived v2 102-byte frames and v2 heartbeats; old frames cannot identify build
capability before local manual permission. Restart the GUI after updating.

The blocker bits, in order, are assessment build, application not ready, robot
network not ready, IMU invalid/uncalibrated/stale, impact, encoders invalid or
uncalibrated, sonar hardware disabled, invalid/stale forward range, clearance
<=25 cm, not stopped, stale motion/navigation, stale line data, motion fault,
and diagnostic scan active. These describe arming prerequisites, not general
fault bits: for example, assessment firmware is healthy but cannot drive by MQTT.
Readiness does not grant GP20 permission or an ARM lease.

Scan result codes 0..7 are idle, queued, acquiring, complete, partial, no valid
returns, hardware disabled, aborted. Valid ray count 0..13 requires four bits;
14/15 are rejected. A partial completed acquisition has profile_ready=1 but
profile_valid=0; the GUI can show its nonzero rays and per-side valid clearance
without granting autonomous bypass permission. Width availability requires a
multi-ray cluster with observed, nonzero exterior returns on both sides.
Physical width_valid remains zero pending calibration. A broad wall, an object
outside the scan limits, or a sensor that never physically rotates cannot
produce a bounded width. The profile expires in the GUI after 15 seconds.


## Optional sensor diagnostics on the telemetry topic

`debug_protocol.py` defines a separate exact schema with marker0xD4. The GUI
routes only14..48-byte0xD4 frames to its diagnostic decoder;128-byte telemetry
and11-byte heartbeat retain their existing codecs and sequence streams.
The diagnostic header is110 bits: marker8, session32, sequence16, uptime32,
kind4, severity2, cumulative dropped16. Kind-specific payloads and final zero
padding are strictly checked. The first twelve kinds cover network, wheel feedback,
line/barcodes, IMU health, navigation, raw sonar echoes, median rays, profile
decisions, command outcomes, queue statistics, raw IMU axes and motion/hump
counter events. Exact bit offsets/ranges are exported in the validation folder.

The separate local body-scan image adds kind 13 (`body_scan_ray`) and 14
(`body_scan_state`), without changing full-telemetry length or the heartbeat.
Navigation value 15 identifies this image; its servo angle remains 90. A ray
carries run/index, commanded body yaw, actual signed left/right wheel travel,
magnetic heading, packed distance (401 = five clean no-returns), valid count and
attempts. State carries mode, phase, reason, run/index/count, provisional track
width, commanded span and elapsed time. These are not calibrated width results.
See [local body acquisition](WIDTH_BODY_SCAN.md) for exact ownership and limits.

The32-slot queue admits with TMO_POL, counts dropped events and discards backlog
older than10 seconds. Normal heartbeat/full telemetry has publication priority;
at most two diagnostics are attempted per50 ms. Failed optional publication
counts as debug loss. No diagnostic is a command or navigation dependency.
The body-scan profile additionally holds its wheels stopped until each ray is
queued; a queue admission failure aborts that diagnostic run. Transport loss
still cannot be used to claim a complete scan: the read-only recorder requires
every index and a final DONE status. Normal mission behaviour is unchanged.

Desktop debug reception requires a current live Pico boot established by normal
telemetry/heartbeat. It rejects retained data, wrong sessions, replay/old sequences
and stale events. Debug data never calls TelemetryState.receive and cannot keep a
robot ONLINE or make stale control data fresh. Record UTC arrival time and Pico
uptime separately. Command-outcome records distinguish queued/published commands
from firmware acceptance; motor target/state acknowledgements are still separate
from physical motion verification. See SENSOR_DEBUG_AND_VISUALIZATION.md.
