# Diagnostic edge-focused sampling

## Scope and observed limit

The earlier production constraint kept HC-SR04 and the car stationary. The user
has since authorized wheel-based body turns to extend the scan. The new local
[body-scan profile](WIDTH_BODY_SCAN.md) is separate from this head-only change.
The manual body turns below were diagnostic controls without wheel commands.
The restricted frontal sweeps at about 50 cm and 100 cm both returned the box
throughout the available head travel. Neither brackets both boundaries, and
neither supports a physical-width number. The close video suggests about
25–30 degrees of deflection each way; that is an uncalibrated camera estimate.
The earlier wide trial was withdrawn after reported endpoint trouble. Keep
the restricted image in use pending mounting/clearance inspection.

The side-looking controls demonstrate that valid echoes and clean no-return
outcomes can be distinguished without a background wall:

* Right control: 6/13 returns, mask 127, transition between commands 90 and
  100. The old fine window sampled 120..140 instead of the transition.
* Left control: 9/13 returns, mask 896, the nearest group ends at command 90
  with repeated no returns at 100/110/120. The old fine window was 50..70.
* The left setup's forward range was intermittently valid when the sweep
  started. Magnetic headings and sensor translations were not independently
  calibrated. Do not stitch these scans into a precise physical width.

## Software improvement

After a detailed stopped sweep, `obstacle_refinement_center()` selects the
midpoint of an observed transition beside the nearest group. It investigates
farther background or a typed clean no-return neighbour; fault/unknown zeros
and uniform all-return profiles do not invent a boundary. When both sides
have candidates, successive request sequences prefer alternate sides.

The existing five fine medians use 5-degree **command** steps around that
midpoint. For the recorded controls the new window is 85/90/95/100/105, so an
additional reading at 95 can halve a 90..100 sampling bracket. This is not a
1–2-degree scan or a physical-angle calibration. Each sweep refines one edge;
the other boundary remains coarsely sampled or unresolved.

Edge samples do not replace the coarse nearest-return location. Mission
coarse/fine localisation is unchanged. Servo writes retain the restricted
1111..1777 us range, forward/startup 1444 us, one-second stopped settling,
stopped-only requests, lease expiry, and STOP handling. No body-turning
controller or motor command is added.

The updated desktop merges the full coarse observations with newer fine
observations. Invalid fine readings supersede older coarse hits. It preserves
the requirement for two adjacent typed no-return observations for tentative
edges and still requires both boundaries for a width estimate. Beam and angle
calibration remain necessary; firmware `width_valid` is not upgraded.

There is no wire-layout change. Reopen the updated dashboard to consume fine
data in detailed width analysis. The image is prepared for later use; it does
not resolve the missing frontal boundaries or justify expanding head travel.

## Build and verification

```sh
SERVO_RESTRICTED_TRIAL=1 bash tools/build_width_estimation.sh robocar_width_edge_focus
telemetry_gui/.venv/bin/python tools/verify_firmware.py \
  --elf build_make/robocar_width_edge_focus.elf \
  --uf2 build_make/robocar_width_edge_focus.uf2 \
  --servo-restricted-trial --stopped-settle-ms 1000 --edge-focus \
  --output validation/width-edge-focus-firmware-manifest.json
```

Host tests use the recorded partial profiles, a bounded synthetic target,
uniform/unknown profiles, and the real acquisition task. They check selection,
unchanged nearest location and mission behaviour, STOP/ownership/settling, and
that a single visible boundary never becomes a full width. Desktop tests check
the narrowed bracket, typed no-return handling, and fine invalids replacing
older data. ELF/UF2 verification establishes binary/profile agreement, not
physical clearance or object-width accuracy.
