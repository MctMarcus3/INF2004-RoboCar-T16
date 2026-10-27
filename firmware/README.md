# Flashable images

Verified copies of the two full-system build outputs are included so a GitHub
clone can be flashed without installing the ARM compiler/SDK first.

- **robocar_full_system.uf2**: autonomous assessment profile, diagnostic MQTT only.
- **robocar_mqtt_bench.uf2**: separate MQTT manual-test profile, local enable and
  fresh sensor/clearance gates. Use for supervised bench checks.

See [SETUP.md](../SETUP.md) and [the manual-test guide](../docs/MQTT_MANUAL_TEST.md).
Nothing flashes automatically. Saved robot settings are outside these image
addresses in reserved flash sectors. No local Wi-Fi/broker credentials are
compiled into these images. Run `python tools/check_release.py` to check hashes
against both manifests and the application source.
