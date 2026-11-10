# Calibrating the scanning head and acoustic width

Current hardware tests use the restricted servo image. Both frontal 50 cm and
100 cm sweeps remain unbounded. The user now allows wheel-based body turns;
see the separate [body-scan acquisition](WIDTH_BODY_SCAN.md) and its pose
calibration requirements. The head-only procedure below does not account for
the sensor moving around the axle during a chassis turn.
Inspect mounting/clearance before changing pulse limits. The procedure below
is for use after sufficient, freely moving physical head travel is established.
Do not flash an older/wider calibration image to bypass that check. See the
[current physical status](WIDTH_SERVO_TRIAL.md) and
[prepared edge-sampling improvement](WIDTH_EDGE_FOCUS.md).

The later overhead photos suggest reduced physical travel. The separate
[bounded servo trial](WIDTH_SERVO_TRIAL.md) tests a wider pulse span while
preserving the existing forward pulse. Validate that travel before fitting
the beam; previously entered command labels are not measured bearings.

Use the current MQTT bench image and dashboard for the 20 cm setup. The bench
image supports the stopped USB angle holds and publishes extra edge probes.
The dashboard matches those probes to the same boot and scan before including
them in the geometry and beam fit.

## Why the two openings matter

The head has separate transmit and receive transducers. For a reflector P,
the reported range is approximately `(distance(Tx,P) + distance(P,Rx))/2`.
One range therefore describes an ellipse, not one point at the commanded servo
angle. Both parallel transducers rotate with the head; their spacing is not a
fixed angular offset to subtract from every servo command. See the bistatic
calibration discussion in [TI's Ultrasonic Sensing Basics, section 2.4](https://www.ti.com/lit/an/slaa907d/slaa907d.pdf).

For a hypothetical 30 mm transducer spacing and a reflector 35 cm along the
head's central axis, the extra path/2 is about 0.032 cm. This small correction
cannot by itself explain almost constant 35–37 cm returns across a commanded
120-degree sweep. Actual servo travel and the combined Tx/Rx detection beam
must be measured. The user reports 30 mm spacing, which has not been
independently verified; the servo model remains unknown.

## 1. Measure the actual head angles

1. Keep the wheels raised, the robot DISARMED and Auto scan OFF. The angle
   holds command the sensor head within its existing travel.
2. Reopen the dashboard, reconnect to the usual broker, and select the normal
   USB serial port in Connection / USB (`/dev/cu.usbmodemMTK3PICO1` on this Mac).
3. Open **Calibrate → Ultrasonic / servo**. The new object-width panel is first.
4. Align a protractor about the servo pivot with 90° along the robot's forward
   axis. The printable [angle template](servo-angle-template.svg) uses 0° right,
   90° forward, 180° left. Its scale does not affect the angles.
5. Click **Hold command 30°**, then measure the direction of the head's central
   axis. Repeat at commands 90° and 150°. Enter the three **physical** angles.
   The expected register comparisons are 1111, 1444, and 1777 µs respectively;
   register status does not measure shaft position. Do not assume the physical
   angles equal their command labels or force the servo shaft by hand.
6. Each click grants a maximum 45-second hold. **Release / recenter**, local
   STOP, sensor disable, or lease expiry cancels it. An armed/moving robot,
   active scan, IMU calibration, or Auto scan prevents a hold. No sonar ranges
   are published as forward clearance while held. A new forward median is
   acquired after recentering.
7. Measure the distance between the centres of the two cans in millimetres.
   Measure from the servo pivot to their midpoint, along the head's axis and
   toward the head's right. Enter signed offsets; zero is only appropriate if
   that displacement really is zero. Enter realistic protractor/range tolerances.
8. Click **Apply measured geometry**, then **Release / recenter**. New geometry
   discards old beam fits. Applying/loading geometry never commands the servo.

Commands 30..150 use the existing restricted pulse range. If measured travel is
small, first identify the servo and verify its specified pulse/angle range and
mechanical clearance. Do not blindly expand to 500–2500 µs. The three-point
mapping interpolates between measured anchors; include nonlinearity/backlash
in the angle tolerance and check intermediate angles separately.

## 2. Measure effective detection margins

For the bench's 20 cm setup, start with a flat, square, centred **20 cm wide**
reference at a measured **20 cm pivot-to-face distance**. The dashboard
prefills these two reference values. Enter the actual ruler measurements if
they differ. Use a fresh stopped scan, then check a different known width
at the same distance. A far-out clean no-echo reading provides a search
interval when intervening samples are missing. The fit requires narrower
edge evidence from the actual sweep or its extra probes.

1. Centre the measured 15 cm box with its flat face square to the robot and
   open space beside it. A background wall is unnecessary. Measure the
   **servo-pivot-to-face** distance; the earlier approximate 35 cm from the cans
   must be adjusted for the mounting offset.
2. Click **Scan while stopped**, keep the scene still, and wait for completion.
   Inspect it within 15 seconds. Both sides need either a farther background
   return or two adjacent slots with five clean no-return attempts each.
   A single invalid echo and a scan limit remain unknown.
3. Enter reference width/distance and click **Fit beam from latest stopped scan**.
   The fit uses the known face edges and measured servo mapping to estimate
   separate right/left detection margins. It rejects unbounded scans and a
   reference distance that disagrees with the selected echoes. Do not force a
   fit when the target is still visible at a sweep limit.
4. **Save profile** stores only numeric local geometry. Load it explicitly after
   a dashboard restart. No credentials are included; no calibration is flashed
   to the robot. Changing the mounting/servo/sensor requires a new profile.
5. Repeat references at several distances. The desktop interpolates between
   reference distances and does not extrapolate beyond their range plus the
   entered ruler tolerance. A single reference is only usable near that range.

For a centred face at distance D with negligible mounting offset, a simplified
estimate is `W = D * (cot(theta_right + beta_right) - cot(theta_left - beta_left))`.
The implementation also accounts for the rotating midpoint offset. The
observed transition is bracketed by the last hit and first exterior sample;
the effective margins beta compensate for beam detections beyond the face's
actual angular edges. They are empirical and depend on the target family,
material, orientation and sensor thresholds, not a universal cone angle.

## 3. Validate independently

Fitting the 15 cm reference is calibration, not proof that it can measure an
unknown object. Test another known width, then several distances, three repeated
sweeps each. Compare the estimate and displayed model bounds against a ruler.
The bounds include sampled edge brackets and entered angle/range/beam
uncertainty; they are not a statistical confidence interval or a guarantee
against unknown systematic error. Broad bounds such as 0–38 cm mean the current
sampling cannot resolve 15 cm accurately, even when the central estimate is 15.

The view labels points as **axis projections** because the receiver does not
report echo bearing. On-axis bistatic range uses `sqrt(r*r - (spacing/2)^2)`;
it is not an exact correction for every off-axis echo. The face-depth model
uses the deepest axis projection in the nearest continuous group and assumes
a locally perpendicular flat face. Tilted, curved, soft, or multiple reflectors
can violate that model. This remains a conditional desktop estimate. Firmware
raw width, `width_valid`, profile validity and navigation clearance are not
upgraded by the PC profile.

For tighter width accuracy, collect finer measurements around **both** detected
transitions with verified shaft angles, then validate the new resolution. If
the required accuracy remains below the acoustic beam/echo ambiguity, use a
sensor that provides angular/spatial information (for example an appropriate
scanning range sensor or calibrated vision system).

## Rebuild and verify

```sh
bash tools/build_width_estimation.sh robocar_width_calibration
telemetry_gui/.venv/bin/python tools/verify_firmware.py \
  --elf build_make/robocar_width_calibration.elf \
  --uf2 build_make/robocar_width_calibration.uf2 \
  --output validation/width-calibration-firmware-manifest.json
```

USB `ROBOPAN 30`, `ROBOPAN 90`, `ROBOPAN 150` return `ROBOPAN OK HOLD` on
accepted stopped requests. `ROBOPAN RELEASE` returns `ROBOPAN OK RELEASE`;
the perception task recenters on its next release. Unsupported positions or
failed state checks return `ROBOPAN ERROR`. Acknowledgement confirms acceptance,
not physical motion. Telemetry packet size/revision remains unchanged. The
calibration hold fields exist only in internal state.
