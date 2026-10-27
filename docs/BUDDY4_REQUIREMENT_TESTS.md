# Buddy 4 requirements and test evidence

Scope: Bettina snapshot 548c39c, plus the IMU-only startup patch and this test update.
FR18–FR21 and NFR13 refer to the supplied Week_6_Design_Review_Template.docx.
Confirm IDs and wording against the final submitted requirements if renumbered.
This is a partial verification record, not a claim that all requirements pass.

## Run

From the project root: `bash tools/test_buddy4.sh`.
The script uses the macOS SDK/compiler when on macOS. No Pico is needed for host tests.
The new executable prints requirement-linked PASS lines. Assertions remain enabled.
Existing regression, numerical-reference, codec, sharing and runtime tests are retained.

## Traceability and acceptance

| Requirement/clause | Automated evidence | Explicit expectation | Remaining work |
|---|---|---|---|
| FR18 stationary bias calibration | FR18-CAL-01 in test_buddy4_requirements.c | 99 samples insufficient; 100 accepted; injected (40,-30,60) mg bias recovered exactly; corrected level pitch/roll within 1 centidegree and magnitude 1000 mg; invalid sample not counted | More variance/boundary cases; actual stationary and disturbed calibration runs |
| FR18 acquire both sensors before valid reporting | test_buddy4_runtime.c | Simulated initialization retry, unsuitable calibration rejection, read error, validity removal and recovery | Real driver register transactions, partial reads, sensor disconnection/reconnection, sample freshness and calibration gating need fuller coverage; sensor driver is mocked in runtime test |
| FR19 pitch/roll/heading calculation | test_imu_numeric.c | 21,420 synthetic poses; calculation errors <=0.10/0.30/0.60 degrees respectively with filters disabled | These are numerical regression bounds, NOT measured physical accuracy; dynamic/filter tests and agreed hardware targets remain |
| FR19 heading-derived turn rate | FR19-RATE-01 | +/-2 degree changes over 50 ms yield +/-40 deg/s within 1 deg/s numerical tolerance; both north crossings; unchanged heading gives zero; duplicate timestamp rejected | Filtered behaviour, sensor update-rate mismatch, long gaps, physical angular-rate reference and motor interference |
| FR20 climb/descent/incomplete sequence | FR20-SEQ-01 and test_imu_monitor.c | Correct directional states; descent alone not counted; incomplete sequence cancels at 500 ms level hold; test-configured 100 ms duration abort resets integration without completion | Public incomplete-event reporting is MISSING: there is no dedicated aborted-event field/counter; cancellation alone does not satisfy detect-and-report wording |
| FR20 completion reporting | FR20-HEIGHT-01 | One completion pulse and one count increment per full sequence; pulse clears next sample | End-to-end consumer delivery and no event loss between reads not demonstrated by this monitor-level test |
| FR20 current/completed/maximum height | FR20-HEIGHT-01 | Constant residual 100 mg uses independent h=0.5*a*t^2 reference; current height within 50 micrometres of synthetic reference, completed height within 1 mm; lower second hump retains maximum, higher third replaces it | Synthetic arithmetic only. Physical model is still magnitude minus gravity, not signed earth-vertical acceleration. Known-hump accuracy targets and measurements remain pending |
| FR21 classifications/impact | FR21-CLASS-01 and test_imu_monitor.c | All seven classifications exercised; 25/26 mg residual stationary boundary; 1499/1500 mg impact boundary; impact overrides classification while retaining climbing state; 300 ms hold expiry | More threshold/retrigger cases, false positives and false negatives under real motion, end-to-end event delivery |
| FR21 defined subsystem interfaces | test_robot_shared.c, test_buddy4_codec.c, test_decode_imu.py | Existing coherent snapshot/fault ownership/freshness and encoding tests pass | These tests do not establish that all generated motion/completion events reach final consumers. Agree local vs MQTT outputs and event retention policy |
| NFR13 intended 100 Hz / 10 ms | test_buddy4_runtime.c | Simulated >25 ms work is recorded as overruns/missed releases | Accounting test does NOT prove deadlines are met. Measure real releases, intervals, execution and misses with the full task workload; agree jitter/observation period/pass criteria |
| IMU bench-mode isolation (supporting check) | test_imu_startup.py | SMP0/1 startup objects reference IMU tasks but not motion/encoder/perception/MQTT/display tasks; incompatible test modes fail compilation | Host static check; verify flashed image banner and physical motor behaviour |

Numerical tolerances above are test design choices for quantization/rounding, not
new agreed physical accuracy NFRs. Timing and classifier thresholds are current
software settings, not proof that those settings are suitable for the vehicle.

## Hardware evidence still needed

Use a record with test ID, firmware commit/build mode, setup/reference, input,
expected result, measured result, pass/fail and log filename. Set acceptance
criteria before scoring results. Do not fill missing measurements with zero.

- HW18: level/stationary startup; disturbed startup; sensor unavailable and recovery.
- HW19: measured positive/negative pitch and roll; known headings and rotations;
  compare the same orientation with motors off and operating. Record reference
  uncertainty. No gyroscope is present.
- HW20: flat-track negative control, incomplete crossings, full known-height humps,
  repeated runs at defined speeds. Record detection results and peak-height error.
- HW21: normal starts/braking/turning/vibration and controlled impact-like inputs;
  record expected class, false/missed indicators and consumer reporting delay.
- HW-NFR13: capture release/processing timing under isolated and integrated loads.
  Earlier logs had overruns; no current timing compliance is asserted.

## Known gaps must remain visible

Do not weaken the FRs to match current code or invent an incomplete-event test
that only checks `idle`. Decide and implement an observable cancellation result,
then test it through the publication interface. Likewise, a height bound check
cannot establish correct integration or physical height accuracy. Passing this
suite means its listed cases pass; it does not close all FR/NFR clauses.
