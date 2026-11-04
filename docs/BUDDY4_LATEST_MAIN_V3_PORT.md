# Buddy 4 V3 port onto the supplied latest main snapshot (4 November 2026)

## Origin and boundaries

Baseline: user-supplied `INF2004-RoboCar-T16-main (3).zip` (source snapshot; no Git SHA supplied).
Buddy 4 source: `INF2004-RoboCar-merged 2.zip` with the reviewed one-wheel pause, entry-hysteresis and V3 descent-confirmation changes. The V3 physical observation is one right-wheel crossing with a two-second rising-side pause, one completed event, zero missed releases, zero IMU errors. Height remained unavailable.

The current main snapshot's non-Buddy-4 implementation is authoritative. In particular, do **not** replace motor/encoder drivers, motor pin mapping, navigation state/protocol, servo, ultrasonic, line following, telemetry GUI or their tests with older files from the Buddy 4 checkout.

## Ported source and behavior

- IMU 100 Hz cyclic release logic, startup/fault/recalibration controls, integer orientation and heading/turn-rate algorithm, shared reporting and compact Buddy 4 codec compatibility.
- Encoder **read-only** odometry adapter and experimental pitch+encoder height modules. No motor or encoder-driver change.
- One-wheel hump entry hysteresis and V3 post-peak descent confirmation, including two-second rising-side pause regression; both roll signs in synthetic tests.
- Isolated, manually pushed IMU+encoder firmware mode `BUDDY4_IMU_TEST=1` and `tools/build_buddy4_imu.sh`. Mode disables motor/navigation startup, networking and manual/line test conflicts; production default remains `0`.
- Buddy 4 tests and additive host cyclic/event-flag stubs. `tests/Makefile` retained main's line-follow, motor and obstacle-profiling tests.
- Historical one-wheel candidate (`buddy4_hump_candidate.[ch]`) is **not active** in the regular firmware; it only compiles when `BUDDY4_HISTORICAL_DETECTOR_TEST=1`.

## Important latest-main differences preserved

The main snapshot uses the corrected wheel/encoder assignments: left motor pins 10/11, right 8/9, left encoder 0/1, right encoder 26/27; it retains the `ROBOT_LINE_FOLLOW_TEST` mode and current robot protocol extensions. Unlike the previous Buddy 4 branch, these main settings are not overwritten. Validate physical encoder polarity and which wheel is lifted against the assembled chassis before relying on travel estimates.

## Validation performed in the preparation environment

- `make -C tests test-buddy4`: PASS, including calibration/recalibration, cyclic runtime, odometry, requirements, one-wheel pause, both roll directions and mutex host cases.
- Main's line-follow, obstacle-profile, motor MMIO, navigation, motion feedback and full binary-protocol tests: PASS in host simulations.
- `make -C tests test`: compiled C targets and passed C tests through the GUI stage, but the full run stopped at `test_dashboard.py` because this environment lacks `PySide6` and `paho-mqtt`. The **unchanged baseline main** hits the same missing-dependency problem here; the full GUI suite is not verified.
- `make -C tests syntax`: ran as a dependency of the full host-test command without error.
- The ARM compiler and Pico W hardware are unavailable in the preparation environment. **No new integrated UF2 or full-system runtime result is claimed.** Build/flash on the user's Mac and test both integrated and IMU-only configurations before merging into team main.

## Remaining limitations

Hump height is still experimental, especially with one wheel. The successful V3 physical test did not validate a numeric height. Latest-main motor/encoder pin remapping and changed integration scheduling require real integration verification. Host tests use synthetic encoder motion and do not prove left-wheel physical performance. Do not push directly to main; use the separate review branch and a PR.
