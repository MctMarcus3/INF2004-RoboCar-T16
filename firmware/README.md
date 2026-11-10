# Flashable images

The images in this directory retain their assessment, MQTT bench and local
line-test roles. The separate HC-SR04 body-scan diagnostics are built with
`tools/build_width_estimation.sh`; they do not replace the canonical images.
See [body-scan setup and validation](../docs/WIDTH_BODY_SCAN.md). The short
coupled floor test has completed; wider scanning and physical width accuracy
still need validation. In the assessment image, GP20 starts autonomy.

Verified copies of the two full-system build outputs are included so a GitHub
clone can be flashed without installing the ARM compiler/SDK first.

- **robocar_full_system.uf2**: autonomous assessment profile, diagnostic MQTT only.
- **robocar_mqtt_bench.uf2**: separate MQTT manual-test profile, dashboard enable and
  fresh sensor/clearance gates. Use for supervised bench checks.

The `_v2.uf2` files are compatibility aliases, byte-for-byte identical to the
corresponding canonical images above. All four are checked by
`tools/check_release.py`; there is no separate v2 behavior. Experimental builds
belong in `build_make/` until verified and published.

The current source preserves the 2 November correction: physical left is
M2/GP10–11 with encoder GP0–1; physical right is M1/GP8–9 with encoder GP26–27.
Verified image/source agreement and motor-register tests do not establish real
wheel direction, encoder polarity, calibration or complete course operation.

Start with the **bench** image and raised wheels. Confirm the robot remains
stopped after boot; then test dashboard enable, each held direction, release,
MQTT loss and local GP21 STOP before floor testing. Assessment GP20 starts
autonomous navigation, so keep that image for the later autonomous checks.

See [SETUP.md](../SETUP.md) and [the manual-test guide](../docs/MQTT_MANUAL_TEST.md).
Nothing flashes automatically. Saved robot settings are outside these image
addresses in reserved flash sectors. No local Wi-Fi/broker credentials are
compiled into these images. Run `python tools/check_release.py` to check hashes
against both manifests and the application source.

Maintainers rebuild and publish each profile with:

```powershell
.\tools\build_full_system.ps1 -Publish
.\tools\build_full_system.ps1 -ManualTest -Publish
python tools/check_release.py
```

`-Publish` runs ELF/UF2/source verification before refreshing the canonical copy,
its `_v2` alias and manifest. It never flashes a device.
# Current full-system obstacle workflow

**Stage 3 now follows fine scanning:** nearest-surface location and a conditional
acoustic width estimate. [Profiling and manual test guide](../docs/STAGE3_OBSTACLE_PROFILING.md).

The current **robocar_full_system.uf2** follows the line, stops on an obstacle,
waits for stationary wheel acknowledgement, scans **30/60/90/120/150 degrees**,
then takes **five fine medians at 5-degree spacing** around the nearest coarse
region. If the edge evidence has a gap the servo can probe, it samples six
unused grid bearings while stopped. Every distance uses three valid echoes.
It recenters and stays disarmed for inspection. Reopen the matching dashboard
to see the follow-up samples and conditional width. See [the profiling guide](../docs/STAGE3_OBSTACLE_PROFILING.md).

## Separate local line-follow diagnostic

`robocar_line_follow_test.uf2` is the local-only, five-second line test requested
for diagnosing IR tracking independently of ultrasonic echo failures. **It has
no obstacle protection.** It boots disarmed, requires GP20, stops on GP21 or line
loss, and permits one run per reboot. Use the updated dashboard and follow
[the exact flashing/testing guide](../docs/LINE_FOLLOW_TEST.md). Its linked mode
and hash are in `validation/line-test-firmware-manifest.json`. This is a distinct
profile from both images described below; it has no `_v2` alias.
