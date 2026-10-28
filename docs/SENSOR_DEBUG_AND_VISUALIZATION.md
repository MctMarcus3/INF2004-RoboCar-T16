# Updated obstacle view, sensor logs and manual controls

Updated 28 October 2026. All changes below are implemented and software-tested.
The new firmware has not been flashed or used to drive the robot automatically.
The supplied live screenshots establish a working telemetry path and sonar
returns, not calibrated width, IMU accuracy or verified physical actuation.

## Which file to flash

For GUI movement testing, copy **firmware/robocar_mqtt_bench.uf2** onto RPI-RP2.
For the autonomous assessment, use **firmware/robocar_full_system.uf2** instead.
Both images include the updated sensors, stopped scan and debug stream. The
assessment image still rejects MQTT driving commands. Exact build settings and
hashes are in the two validation manifests; `python tools/check_release.py`
checks the copies against the application and both matching binary codecs.

After flashing, close the existing dashboard and double-click
**telemetry_gui/run_dashboard.cmd**. Keep the laptop broker running and reconnect
using the existing profile. Connection/USB settings now collapse after connection;
expand the button at the top to edit them. Saved robot network settings are
outside the firmware image and are preserved. Sonar acquisition now enables at
boot for the wiring you have confirmed, without a repeated USB confirmation.
This setting does not measure ECHO voltage or establish physical servo movement.

## Read the obstacle view

1. Disarm the manual session and wait for stopped motors. Click **Scan while
   stopped**, then keep the robot still for about 8–15 seconds.
2. Verify that the ultrasonic sensor itself rotates with the powered GP12 servo.
   A changing software angle is not feedback proving physical movement.
3. The right panel is now a top-down view. Forward and lateral distances are
   labelled in centimetres; the triangle is the sensor/robot origin. Teal marks
   the nearest return group, grey farther returns, and other colours other groups.
   Points are measured acoustic returns. Joined points are adjacent samples, not
   a reconstructed box outline. Rays are optional.
4. Choose **Auto focus**, **Fit all** or a fixed range. If returns are clipped,
   the plot says so; zoom out to inspect the background. Hover a point for its
   angle/range/coordinates. Scan progress, profile age and missing rays are shown.
5. A labelled **estimated acoustic span** appears only when at least two
   contiguous foreground returns have a valid farther return immediately beyond
   each side. Edge-angle intervals and a local flat-face sampling bracket expose
   the coarse 10-degree resolution. This bracket excludes acoustic beam error
   and is not a statistical confidence interval or a physical accuracy guarantee.
6. If width is unresolved, read the reason and practical hint. Unknown echoes
   are not assumed to be empty space. A group reaching the scan limit, a missing
   neighbouring echo, a single ray or absent background evidence cannot establish
   both edges. Nearly identical slant ranges suggest checking servo rotation or
   a broad target; they do not prove a wiring fault.

The former firmware grouped returns within six centimetres of the shortest
**slant range**. A flat box face can have longer edge ranges while remaining at
the same forward depth. Both firmware and GUI now use projected forward-depth
continuity, with a provisional max(6 cm, 15% of depth) grouping tolerance and
observed farther exterior returns. The span is the sampled lateral extent.
This is a geometry heuristic, not calibrated object recognition. Separate objects
at similar depth may remain indistinguishable with thirteen wide-beam samples.

The GUI interpretation remains advisory. It can explain usable partial data
without relaxing firmware navigation checks. Physical `width_valid` remains false.
The firmware still requires the full conservative profile/fine-scan checks before
autonomous bypass. Profiles expire after 15 seconds; request another scan to
refresh. See the labelled synthetic preview in the GUI folder for the layout.

## Sensor debug logs

The **Sensor debug logs** tab receives both ordinary telemetry-derived summaries
and the new firmware diagnostic frames. Select a subsystem and minimum severity.
**Pause view** freezes display only: collection continues into the bounded buffer.
**Clear** clears the buffer/view. **Export logs** exports the selected buffered
records as JSON Lines or CSV using a background worker. Files use UTC timestamps
and separate robot uptime/session/sequence fields.

| Subsystem | Useful records |
|---|---|
| Network | Broker/liveness changes, robot Wi-Fi/MQTT phase and IP, firmware log drops |
| Motors | Targets and measured tenths cm/s, encoder totals/invalid transitions, signed PWM percentage, stopped/busy/failure flags, deadline counters |
| Line | Left/right IR, line state, Code39 value/sequence, dropped capture edges and sample age |
| IMU | Raw sensor-axis mg/milligauss, vehicle orientation, flags/age, read/deadline errors, motion/hump states, completion/impact counters and height validity |
| Sonar | Each scan ping's raw centimetres or rejection, requested angle/stage, median samples/attempts, profile decision, boundary/width availability and desktop geometry reasons |
| Navigation | State/action, safety holds, faults, ownership generation and scan/motion sequences |
| Commands | Queued command, robot accepted/rejected outcome, manual sequence, ARM/STOP state acknowledgements |

PWM is the controller output; complete PID integrator/internal-error histories
are not transmitted. Raw sonar centimetres are the driver's individual echo
conversion before median filtering, not an oscilloscope pulse-width capture.
IMU raw axes are sensor coordinates before the retained vehicle-axis rotation.
The IMU motion class is not proof the chassis is stationary; encoders determine
motor-stopped status. Read validity and timestamps alongside every numeric value.
Encoder totals are modulo 2^32: a value near4294967295 can represent reverse
counts across zero, not billions of physical wheel turns.

Firmware logs use a fixed **32 × 48-byte** packet buffer and a priority-inheritance
mutex with **poll-only** admission. Busy/full logging drops events and increments
saturating loss counters; sensor tasks never wait for logs or call MQTT. Typed
snapshots are nominally 1 Hz with bounded/coalesced change events; scan pings and
medians are captured as acquired. The radio publishes normal telemetry/heartbeat
first and at most two diagnostic frames per 50 ms. Stale queued events are omitted.
Debug loss does not change navigation state. MCU timing under full physical load
still requires measurement.

The desktop keeps **2000 records**, displays the newest **250 matching rows** at
most four times per second, and caps each explicit export at **4 MiB**. Oldest
records are evicted; queue/drop/rejection counts are visible. No automatic endless
disk recording is created. Credentials/configuration bodies are never sensor-log
fields. Sonar `profile_*` sensor metadata remains available in logs.

Diagnostics use a separate sequence on the same telemetry topic. They never
refresh main telemetry freshness or heartbeat. Retained, old-boot, replayed or
stale debug frames are rejected; full telemetry must establish the current boot.

## Manual controls

The **START / ENABLE, STOP / DISARM, FORWARD, BACKWARD, LEFT and RIGHT** panel is
always visible. After loading the bench image and satisfying readiness checks:

1. Raise the wheels for the first checks, keep forward clearance above25 cm,
   and use 200 ms telemetry.
2. Press and release **GP20**, then click **START / ENABLE within15 seconds**.
   START also opts in on the PC; a separate checkbox click is no longer needed.
3. Directions stay disabled until fresh robot telemetry acknowledges
   **MANUAL ARMED**. Hold a direction; release requests zero target. The panel
   distinguishes a queued request from confirmed robot wheel targets.
4. **STOP / DISARM**, unchecking the session, focus loss, stale communication,
   local **GP21**, faults or the sender-based 500 ms lease ends permission.
   A STOP acknowledgement requires newer, live, same-boot telemetry reporting
   disarmed and motors stopped; cached values cannot acknowledge it.
5. Repeat local GP20 permission before re-arming. Assessment firmware remains
   diagnostic-only. Physical braking, motor polarity and actual speed require
   hardware verification; target acknowledgement is not proof of wheel motion.

## IMU checks and delivered evidence

The [IMU review](IMU_REVIEW_20261028.md) records driver/monitor fixes and limits:
bad magnetic data/read failures are rejected; circular roll filtering and delayed
turn-rate timing are corrected; provisional low-gravity tilt rejection and
height validity now prevent misleading results. The heading/turn source is the
magnetometer, not a gyroscope. Separate magnetic data-ready timestamps are not
implemented; the75 Hz magnetometer can repeat samples in the100 Hz task.

Software evidence includes strict C tests, real-driver I2C stubs,21,420 numerical
orientation fixtures, scan geometry/partial/cancel tests,90,000 concurrent logging
attempts, all diagnostic schemas/C-to-Python fixtures,51 GUI units and isolated
real-broker integration. Reports are in **validation/** and the GUI folder.
The new representation inventory covers40 ARM records/383 members and separate
diagnostic wire fields. Static main RAM is67,060 bytes for assessment and67,076
for bench. The measured1592-byte increase from commit3540055 includes this whole
integration update; it is not a pure logging or packing saving. Runtime kernel
allocations, stack high-water and physical timing remain unmeasured.

Remaining physical checks: ECHO voltage and continuity; powered servo direction
and sensor mounting; known-distance/known-width objects at several ranges;
IMU axis signs, stationary calibration and magnetic interference with motors;
wheel polarity/encoder scale/PID/stopping; IR/barcode behaviour; scan/control
deadlines and complete autonomous course operation.
