# Buddy 4 Real-Vehicle Tuning Guide

Do not present the default thresholds as final experimental results. Tune them
using the exact sensor mounting, vehicle, motor speed, surface, and humps used
for the project demonstration.

## 1. Confirm the axes

Keep the vehicle flat:

- Pitch should be close to 0 degrees.
- Roll should be close to 0 degrees.
- Acceleration magnitude should be close to 1 g.

Raise the front of the vehicle. Pitch must become positive. Lower the front.
Pitch must become negative. Tilt the left side upward and record the roll sign.
If pitch uses the wrong axis or sign, fix the axis mapping in the sensor driver
before continuing.

## 2. Record stationary noise

Place the running vehicle on the test surface with its motors stopped. Record
at least 20 seconds of output. Calculate or observe:

- largest absolute pitch fluctuation
- largest acceleration magnitude fluctuation from 1 g
- largest false magnetic turn rate

Set stationary and turn thresholds above this noise floor with margin.

## 3. Tune magnetic heading

Keep the sensor away from motors, motor cables, magnets, and steel brackets.
Rotate the full vehicle slowly through all headings while recording raw
magnetometer values.

For each axis:

```text
offset = (maximum + minimum) / 2
```

Apply the offsets once after `buddy4_init()`:

```c
imu_monitor_set_magnetometer_offsets(&buddy.monitor,
                                     x_offset,
                                     y_offset,
                                     z_offset);
```

This corrects basic hard-iron offset. A full soft-iron matrix calibration is
outside this starter implementation.

Run the motors and check heading again. If heading changes while the chassis is
not turning, magnetic turn rate is not trustworthy at that mounting position.
Move the sensor farther from the motor wiring or combine Buddy 4 data with the
vehicle controller's steering information.

## 4. Tune impact detection

Start with `impact_threshold_g = 2.5`. Run normal driving, starts, stops, turns,
and all intended humps. The threshold must be above the largest normal peak.
Then perform only the safe collision test allowed by the project procedure.
Choose a threshold that separates normal peaks from that controlled event.

Do not crash the vehicle hard enough to damage the sensor, battery, chassis, or
people nearby.

## 5. Tune hump entry and exit

Log several flat-road runs and several runs across every test hump.

Starting values:

```text
climb_pitch_deg    = 4 degrees
descend_pitch_deg  = 4 degrees
level_pitch_deg    = 2 degrees
hump_entry_samples = 5 samples (50 ms at 100 Hz)
hump_exit_samples  = 10 samples (100 ms at 100 Hz)
```

Raise climb/descend thresholds if rough ground creates false humps. Lower them
if shallow humps are missed. Increase sample counts if brief vibration causes
state changes. Avoid making them so long that a short hump completes before
the state machine reacts.

## 6. Calibrate hump height empirically

Double integration is very sensitive to bias. Use humps with independently
measured heights, for example 20 mm, 40 mm, and 60 mm.

For each height:

1. Run at the intended vehicle speed at least five times.
2. Record `last_hump_height_m` for every run.
3. Calculate the mean and spread.
4. Compare measured output to physical height.
5. If the relationship is consistent, fit a correction such as:

```text
corrected_height = scale * estimated_height + offset
```

Apply a correction only after collecting evidence. If estimates vary heavily
with speed, report that dependence and either constrain demonstration speed or
obtain speed/distance information from the wheel subsystem.

## 7. Acceptance checklist

- No false hump on three flat-road runs.
- Every required hump detected in at least five repeated runs.
- Climbing occurs before descending.
- Completed hump count increments exactly once per hump.
- Highest-hump result selects the physically tallest test hump.
- Normal bumps do not trigger collision.
- Controlled impact triggers collision.
- Turning does not trigger while motors run straight.
- All chosen thresholds and test conditions are written in the terrain report.
