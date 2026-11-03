# Dashboard and sensor review — 28 October 2026

Current automatic-scan, calibration, command-feedback and 128-byte protocol instructions: [Auto scan and calibration guide](AUTO_SCAN_AND_CALIBRATION.md).

## Latest control and readout fixes

The current verified checksums are in `validation/manual-firmware-manifest.json`
and `validation/firmware_manifest.json`. The 3 November branch repair refreshes
both canonical files and their identical `_v2` aliases from the corrected wheel map.
Close/reopen the dashboard after updating and flash the new bench image for
manual testing; an already running window keeps its previous Python code.

In the latest screenshots, 23 cm forward clearance is below the >25 cm arming
requirement. A different frame shows telemetry 1.3 seconds old, above the 500 ms
manual freshness requirement. These are independent blockers. Provide at least
40 cm clear space for an initial bench test, wait for steady fresh packets,
press/release GP20 again, then START / ENABLE. The controller continues requiring
forward clearance for reverse and turn tests too. The update does not bypass it.

The manual panel is now a directional pad: FORWARD above, BACKWARD below,
LEFT/RIGHT beside a red STOP, with a separate green START / ENABLE button.
START is the PC opt-in; there is no additional visible session checkbox.
The badge distinguishes locked, ready, enabling, armed and direction-request
states. The adjacent reason and its hover text explain missing permission,
heartbeat, stale data or a returned rejection. Hold an arrow with the mouse;
release stops the request. A brief click is intentionally not latched motion.
Changing focus, leaving a held button, disabling controls or hiding the panel
releases the request. The firmware still enforces its own leases and gates.

Two concrete network bugs were corrected. Failed heartbeat enqueues now retry
after 50 ms without consuming sequence numbers; bulk telemetry/debug traffic
waits for the small heartbeat enqueue. The network owner's snapshot-age check
now uses the same bounded cross-core timestamp rule as the control readers,
accepting publication skew up to 20 ms and rejecting larger future stamps.
The GUI checks subscription enqueue/SUBACK results and shows heartbeat-topic
failures. Live telemetry alone cannot stand in for a heartbeat; reconnect also
requires a new complete telemetry frame before manual controls can unlock.

IMU numeric cells now retain the last valid number for at most three seconds
instead of alternating with multi-line error messages. An amber number is
historical; hover it for its own sample age. **Readout status**, **Last IMU
report** and the advancing age remain separate. Invalid height clears its
numeric cell. This presentation cache never changes raw telemetry, validity
flags or the 100 ms control freshness limit and is erased on a new boot.

This behavior now also covers wheel speeds/targets/travel/counts, line/IR levels,
barcode and forward distance. A sensor value stays in its cell; **Wheel / IR /
Range readout status** and acquisition age state whether it is receiving,
delayed, invalid or unavailable. Brief gaps do not replace values with long
"stale" text. Invalid samples never overwrite the last valid reading, and held
values expire after three seconds or a robot boot change. Routine 200 ms packet
spacing does not flash the number color at the stricter control deadline.

A further transport regression was reproduced with the actual network-owner
module: full telemetry could fail to fit the MQTT output ring while smaller
diagnostics still fit and consumed space before the next attempt. Full frames
now retry at 50 ms and suppress debug drain until queued. Snapshot age is also checked against a clock read after the cross-core copy, so preemption cannot make a fresh producer snapshot appear to come from the future. A pending status request
cannot defeat that retry cadence. This fixes a software starvation path; physical
radio delivery still needs checking after flashing. RAM and wire size are unchanged.

**Scan while stopped** now reports locally queued, robot-reported acquisition,
completed profile, rejected and timed-out feedback. New same-boot telemetry is
required to advance the state. A publish failure is visible, and no automatic
retry is sent. The button explains stale packets, an active local manual
permission/session, a concurrent scan, calibration, motion or PWM-register faults.
A short forward distance does not prevent a disarmed diagnostic sweep. Commanded
angles still do not measure physical servo position.

The **Calibrate** arrow opens a menu for each sensor. The main button opens the
current sensor's workflow. The dialog adds:

- IMU preparation, 200-sample progress, retained failure results and RAM-only bias.
- Ultrasonic collection of ten distinct forward acquisitions, median, min/max,
  spread and known-reference error. Repeated UI ticks/status republishes cannot
  create extra samples. A noisy, canceled or restarted trial keeps the previous
  completed result. No automatic offset or physical-width calibration is claimed.
- A measured-distance wheel trial, fresh start/end count captures and candidate
  counts/metre. Small/no-count trials are rejected; no motor motion or parameter
  changes are performed.
- WHITE/BLACK IR captures with separate left/right contrast and polarity results,
  plus barcode dropped-edge guidance. Hardware trimmers still require adjustment
  by hand. A capture can wait for the next fresh packet rather than flickering
  enabled/disabled between telemetry updates.
- An explicit JSON check-report export. Passive check results live in this GUI
  session; export preserves evidence but does not save calibration on the robot.

The sonar plot adds point IDs, optional angle/range labels, hover details,
depth-continuous observed segments and highlighted foreground/background
groups. Orange brackets identify sampled angle intervals around supported
boundaries. Estimated width and sampled return span have separate dimension
lines. Missing rays are not joined into invented surfaces. Expired scans remain
gray/dashed and cannot provide current width. Nearly equal ranges explicitly
warn that an arc projected from commanded angles is not proof of an outline.

In the supplied screenshot, Auto scan is OFF and the last profile is 25.7 s old,
past the 15 s display-validity limit. A fresh scan is needed; independent physical
servo rotation is also still unverified. All 13 samples can be valid distances
without showing either edge of a box. Verify the sensor actually sweeps, keep
the robot stopped, and place a smaller box with reflecting background visible
beyond both sides. The software cannot infer physical width from a fixed sensor.

The current images include these firmware fixes. Use the bench image for the
directional controls and close/reopen the matching GUI. Software verification
includes 127 GUI unit cases, 38 native programs and 40 isolated broker checks.
Actual D-pad mouse events cross a real loopback broker and receive synthetic
robot target acknowledgements in the manual test. The real firmware's motor/PID
path is exercised separately with modeled feedback and motor registers; no
physical movement, servo operation or width accuracy is claimed.

## Run the matching desktop and firmware

Close the old dashboard and open `telemetry_gui/run_dashboard.cmd` in this
repository. Keep your laptop broker running, open **Connection & USB**, load
your existing profile and connect. Local credentials and saved robot network
settings have not been replaced.

For MQTT manual controls, flash **firmware/robocar_mqtt_bench.uf2**. For the
autonomous assessment, flash **firmware/robocar_full_system.uf2**; assessment
MQTT remains diagnostic/configuration only. These filenames now contain new
builds. Copy only the chosen image onto RPI-RP2, then let the Pico reboot.

Sonar acquisition starts enabled after reboot for the hardware the operator
has confirmed. There is no repeated USB confirmation checkbox. This setting
does not electrically measure ECHO voltage, confirm the physical servo port,
or arm the motors. Optional legacy `ROBOSONAR 0/1` commands still disable or
enable acquisition for the current session. Restart restores the configured
enabled default.

Keep the robot level and still during startup calibration. For a manual bench
session, raise the wheels initially, wait for current valid sensors and more
than 25 cm forward clearance, press/release GP20, then click **START / ENABLE**
within 15 seconds. Directions enable only after the robot acknowledges arming.
Hold a direction to move; release requests zero target. **STOP / DISARM** and
local GP21 end the session. See `MQTT_MANUAL_TEST.md` for the existing timeout,
connection-loss and assessment separation rules.

## Layout

The dashboard separates **Overview**, **Ultrasonic**, **IMU & terrain**,
**Debug logs**, and **Connection & USB**. Manual controls and broker/robot
status remain visible. Details scroll vertically instead of compressing all
sensor cards and the connection form into one screen. Long values, explanations
and status messages wrap. Synthetic preview images are labelled; they are not
robot measurements.

## What the width numbers mean

**Ultrasonic information** shows these separately:

| Display | Meaning |
|---|---|
| Estimated object width · acoustic | Approximate width from the midpoints of two observed foreground/background edge-angle intervals, assuming a locally flat face at the group's median forward depth. Rounded centimetres; uncalibrated. |
| Observed return span | Lateral extent of the nearest group's sampled echo returns. It may be shown when the group is unbounded; it is not the object's physical width or a guaranteed physical lower bound. |
| Calibrated physical width | Unavailable until physical calibration/validation has established it. |

The binary firmware field `apparent_width_cm` retains its existing meaning:
sampled acoustic span. No protocol layout or meaningful bit count changed for
the new desktop-only edge-midpoint estimate. The firmware does not use this
estimate for navigation. Both sides still require valid farther background
returns before the GUI presents an estimated object width. Missing echoes are
unknown, never assumed to be open space. An inconsistent flat-face model
suppresses the estimate. Stale, unfinished and disabled profiles suppress
current dimensions.

Thirteen valid samples do not guarantee two observable edges. A wall, a box
covering the whole field of view, background clutter, missing returns, or a
stationary servo can leave width unresolved. The GUI displays a reason and
testing adjustment. Put a flat box square to the sensor with reflecting
background visible beyond both sides; keep the robot stationary and repeat
**Scan while stopped**. Compare several positions with a ruler.

The scan projection assumes that the servo actually follows the commanded
angles. The user reported changing software angles with no physical rotation.
That hardware symptom is still unresolved. The code uses GP12 at 50 Hz; there
is no servo-position feedback. No width estimate from a physically stationary
sensor should be treated as a measured object width.

## Bugs addressed and evidence

- The desktop's equal-distance obstacle selection now follows the firmware's
  nearest-to-forward tie break, avoiding different selected groups on screen
  and in telemetry.
- Packed distance values 401–511 are rejected by profile geometry instead of
  being projected as valid farther background. Valid distances remain 1–400 cm;
  zero means no valid return.
- The desktop advances sensor acquisition ages between MQTT packets so slower
  telemetry cannot keep old IMU/range/line/motion readings apparently current.
- IMU configuration validation rejects values outside the documented semantic
  turn/impact/stationary ranges before modifying filter state. This does not
  retune the physical sensor or claim magnetic heading accuracy.
- Network/reconnect, binary codec, manual-command, encoder, PID, acquisition,
  failure/recovery and concurrency tests are rerun. The latest heartbeat enqueue
  and snapshot-age defects, their fixes and regressions are described above.

Reproducible results are in `validation/host-tests.json`, both firmware
manifests, `telemetry_gui/integration-results.json`,
`telemetry_gui/manual-integration-results.json`, and
`validation/diagnostics-gui-integration.json`. Broker tests use isolated
loopback brokers and synthetic data, with no USB, real robot topics or actuators.
The representation inventory is regenerated with the Cortex-M0+ compiler.

Software builds and tests cannot establish physical servo movement, echo
accuracy, calibration, PID tuning, wheel slip, magnetic interference or complete
course operation. Those still require testing on the assembled robot. Neither
flashing nor robot driving is performed automatically.
