# IMU software review — 28 October 2026

This records the active integer C/µT-Kernel implementation. Older Buddy 4
documents describe an earlier floating-point and eight-byte-telemetry stage;
they are historical context, not the current full-system interface.

## Hardware interpretation checked

The LSM303DLHC contains an accelerometer and a magnetometer, **no gyroscope**.
Pitch/roll are acceleration-derived tilt, heading is tilt-compensated magnetic
heading, and turn rate is a filtered heading derivative. The rate is therefore
not an independently measured gyro rate. It is sensitive to magnetic noise,
sample holding, filtering and motor/steel interference.

The driver settings were checked against ST's *LSM303DLHC — Ultra-compact
high-performance eCompass module: 3D accelerometer and 3D magnetometer*,
DocID018771 Rev 2, November 2013. The supplied workspace file is
`Embedded_project_codex/lsm303dlhc.pdf`; the primary online copy is
[ST's datasheet](https://www.st.com/resource/en/datasheet/lsm303dlhc.pdf).

- Accelerometer CTRL_REG1=0x57 selects 100 Hz XYZ. CTRL_REG4=0x98 enables
  block-data-update, high resolution and ±4g. Table 3 specifies 2 mg/LSB at
  this range. The twelve useful bits are left justified and decoded little endian.
- Magnetometer CRA=0x18 selects 75 Hz (Table 72); CRB=0x20 selects the
  ±1.3-gauss setting. Table 75 specifies 1100 counts/gauss for X/Y and
  980 for Z, and raw output range -2048..2047. The driver correctly reads
  big-endian registers in **X, Z, Y** order.
- The existing ninety-degree sensor-to-vehicle axis conversion is retained:
  vehicle X=sensor Y, vehicle Y=-sensor X, vehicle Z=sensor Z, for both sensors.
  Its correctness for this particular physical mount remains unverified.

## Fixes implemented

1. Magnetic outputs outside ST's documented raw range are rejected before
   scaling or use as heading. An I2C transaction completing successfully does
   not make malformed/out-of-range sensor values valid.
2. Every combined-read failure clears the sample validity flag. Old numeric
   storage is not a new measurement and must be ignored when validity is zero.
   The acquisition runtime does not copy those failed-read values into its
   published orientation. It marks IMU_READ_ERROR, increments read_errors and
   clears IMU_VALID instead.
3. Direct console printing was removed from the register acquisition path.
   Failed I2C operations can recur at the acquisition rate; console output
   could block or mask interrupts. The structured diagnostic path reports
   errors/counters and rate-limits successful raw samples without sensor I/O
   or network operations in the acquisition task.
4. Roll filtering now follows the shortest circular path across ±180 degrees,
   avoiding an erroneous excursion toward zero when an inverted sensor crosses
   that boundary.
5. Heading-derived turn rate uses actual sample elapsed time. Previously the
   integration interval cap could inflate the rate during a late 50–100 ms
   sample. Negative rates retain signed arithmetic. Hump integration still uses
   its deliberately bounded interval.
6. A corrected acceleration norm below **250 mg** is rejected because a nearly
   absent gravity vector cannot support this tilt estimator. This is a
   **provisional conservative software observability gate**, not a measured
   sensor noise/accuracy limit. Impact samples above the impact threshold are
   still processed; this is not an upper-acceleration rejection gate.
7. The geometric hump-height validity bit additionally requires IMU_VALID.
   A newly acquired sample during the three-success recovery window cannot
   advertise a valid height while orientation remains invalid.
8. Configuration validation now rejects turn thresholds above 7200 tenths of
   degree/s and impact/stationary thresholds above 14188 mg. Those values fit
   the packed containers but exceed their documented semantic ranges. Rejection
   leaves filter/history state unchanged; the normal default thresholds are
   unchanged. A negative host regression failed before this guard and passes
   after it, including acceptance of the documented upper bounds.

After a failed read or a gap exceeding the freshness limit, existing runtime
logic resets incomplete hump/velocity/filter state, invalidates the geometric
height baseline and requires three consecutive successful processed samples
before setting IMU_VALID. Historical completed hump results are retained.
Consumers separately apply the 100 ms age limit and clear height validity on
stale/future/unknown samples. Neither an old number nor a fresh MQTT heartbeat
establishes fresh sensor validity.

Successful raw diagnostic samples are in **sensor coordinates**, in mg and
milligauss, before the ninety-degree vehicle conversion. Compare those units
and axes with the displayed vehicle pitch/roll before interpreting a sign.
The raw logging function is `robot_diagnostics_imu_raw(const imu_sample_t *)`;
it is a bounded nonblocking enqueue and owns its rate limit. Invalid raw numeric
fields are not emitted as usable measurements.

## Software verification

`test_lsm303_driver` compiles the actual register driver against scoped I2C
stubs. It checks initialization settings, identity/cleanup, both byte orders,
X/Z/Y order, scales, each-axis out-of-range rejection, I2C errors and short
transfers. No sensor or bus hardware is exercised.

`test_imu_numeric` retains 21,420 synthetic three-dimensional orientation
fixtures. Measured maximum numerical errors against those reference fixtures
are pitch 6, roll 11 and heading 21 centidegrees. Added cases check circular
roll filtering, positive/negative rates over a 75 ms interval and rejection of
all integer norms below the new 250 mg threshold without changing history.
These are numerical/model results, **not physical sensor accuracy**.

The existing monitor and real-runtime/simulated-sensor tests pass, including
tilted calibration rejection, initialization retry, failed-read invalidation,
three-success recovery, impact hold, incomplete hump reset and overruns.
The firmware build and overall test manifests are generated by the integration
workflow separately from this review.

## Limits and hardware checks still required

- The combined acquisition task runs nominally at 100 Hz while the magnetometer
  is configured for 75 Hz. The driver does not currently read data-ready status
  or maintain a separate magnetic acquisition timestamp; successive combined
  samples can therefore reuse a magnetic conversion. The combined timestamp is
  completion of the I2C read, **not proof that each sensor produced a new sample**.
  A frozen plausible register value is not independently detected. This review
  does not change the cadence or claim true 100 Hz heading updates.
- Startup calibration is a known-level, stationary **one-pose accelerometer
  bias calibration**, not six-pose scale/misalignment calibration. Keep the
  chassis level and still for the roughly two-second acquisition. Rejected
  startup calibration retries; repeated rejection should be diagnosed, not
  bypassed.
- No new hard/soft-iron magnetometer calibration or north/declination accuracy
  claim is introduced. Offsets default to the existing values. Test heading
  repeatability and raw magnetic values with motors off/on and away from steel.
- The IMU motion label STATIONARY is an acceleration-based classification.
  A constant-speed vehicle can have near-zero acceleration; use encoder speed
  and the explicit motor-stopped state to judge physical movement.
- Verify axis/sign with level, nose-up/down, roll-left/right and known-heading
  poses. Check read-failure/freshness behaviour on hardware, scheduling/I2C
  timing, calibration thresholds, impact sensitivity and known reference humps.
  Encoder-based height remains a body-pitch/wheel-slip dependent estimate.

No robot was flashed or driven, and no physical calibration or sensor accuracy
was established by these software tests.
