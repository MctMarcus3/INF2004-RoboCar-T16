# Software verification evidence, 27 October 2026

The integrated firmware was built and inspected, **not flashed**. No integrated
hardware result is claimed. Start with [the setup guide](../docs/INTEGRATED_SYSTEM.md)
and [requirement status](../docs/REQUIREMENT_TRACEABILITY.md).

`repository-layout.json` records a clean staged-tree export check: source/image
checks and the host suite pass without an external sibling GUI folder. See
[SETUP.md](../SETUP.md) for installing dependencies on a fresh clone.

- `firmware_manifest.json`: exact UF2/ELF SHA256, matching flash bytes, RP2040
  family/blocks, all-subsystem linked symbols, SRAM flash-save routines, reserved
  settings sectors, source hashes and actual ELF static RAM/flash size.
- `host-tests.json`: 32 passing native programs (31 tests plus a layout reporter)
  and six passing Python programs, including the 49-test desktop unit suite.
  Strict native compile/syntax checks used C11, `-Wall -Wextra -Wpedantic -Werror`.
  GPIO/kernel/network models are explicitly identified in test output.
- `representation.json`, `.csv`, `_fields.csv`, `_wire_fields.csv`, and the two
  ARM `.s` probes: measured Cortex-M0+ layout for 39 records / 351 members,
  controlled scalar reference comparisons and complete full-wire bit offsets.
  These are per-record comparisons, not historical whole-firmware RAM savings.
- [Desktop integration record](../telemetry_gui/integration-results.json):
  13 passed PC-only checks with real anonymous/authenticated Mosquitto brokers,
  binary simulator and native Qt GUI. This does not exercise Pico radio or USB.
- `manual-firmware-manifest.json`: separate opt-in bench image, with a linked
  manual command handler; the assessment manifest proves that handler absent.
- [Manual GUI/broker checks](../telemetry_gui/manual-integration-results.json):
  six additional checks with an isolated loopback broker and PC fixture.
  No commands were sent to the real robot.

Host tests include encoder wrap/remainders, PID, framed barcode capture/overflow,
known synthetic hump geometry and freshness, scan geometry/unsafe-gap rejection,
navigation stop/bypass/reacquisition, coherent concurrent state/IRQ rings,
USB/profile bounds, mocked actual lwIP adapter recovery, torn configuration
records and C/Python protocol interoperability. The sonar test simulates MMIO and
pauses the real ISR before committing an echo across revoke/re-enable; obsolete
results cannot refresh measurements. These models do not reproduce all physical
interrupt ordering or scheduler timing.

The final full telemetry has 840 meaningful bits / 105 bytes; heartbeat has
84 bits / 11 bytes. Diagnostic command lengths are one or two bytes. All
65,536 two-byte command words, all allowed telemetry periods and 1,000 randomized
full-frame round trips were checked. A same-field compact JSON reference is
1,466 bytes. Transport/topic overhead is excluded from this comparison.

Current static main RAM is 66,956 bytes for assessment and 66,972 for the bench
image. The manifests record exact flash sizes and hashes. Remaining main RAM is
not measured free heap: dynamic kernel allocations,
task stacks and runtime peaks must still be measured. Physical ECHO voltage,
USB save/reboot, Wi-Fi recovery time, control/scan deadlines, calibration,
accuracy and complete autonomous operation remain unverified. Apparent acoustic
width is explicitly uncalibrated and physical width validity remains false.

Reproduce using `tools/test_full_system.ps1`, `tools/build_full_system.ps1`,
`tools/verify_firmware.py`, `tools/measure_representation.py` and the desktop
folder's `integration_test.py`. `tools/package_release.py` creates a public
source/GUI/UF2 bundle without local credentials or virtual environments.


28 October sensor/debug update:

- `diagnostics-gui-integration.json`:10 additional isolated Mosquitto/Qt checks,
  including actual C encoder output, every subsystem, filter/pause/export and
  proof that diagnostic-only traffic cannot refresh robot liveness.
- `diagnostic-overhead.json`: measured static RAM change from commit3540055
  (1592 bytes), with its scope/limits;32x48-byte packet storage separately.
- `diagnostic_wire_fields.csv`: all twelve minimum-bit record schemas and
  header/payload offsets. Native tests exercise90000 concurrent producer attempts;
  Python tests cover1800 diagnostic round trips plus actual C vectors and complete
  descriptor agreement. The39-record/351-member ABI inventory includes logger
  state. The49 GUI units include top-down geometry, log bounds, source IMU age
  handling and fresh same-boot STOP acknowledgements.
- GUI previews are explicitly SYNTHETIC. The new debug dashboard preview is in
  telemetry_gui/debug-dashboard-preview.png. Physical width/IMU/motor accuracy
  is not inferred from screenshots or passing software tests.
