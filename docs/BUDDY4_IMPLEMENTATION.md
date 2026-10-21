> Marcus merge update: read MERGE_README.md first for current task layout, GPIO conflict handling and validation limits.

# Buddy 4 implementation and validation record

## Implemented in this change set

- Active micro T-Kernel task calls Buddy 4 init, known-level stationary bias
  calibration, and periodic acquisition/processing. Existing 90-degree mounting
  conversion and GP4 SDA / GP5 SCL I2C0 mapping are retained.
- Nominal 10,000 us releases use the RP2040 monotonic hardware timer; measured
  elapsed time remains the processing input. Scheduler sleeps round up to whole
  milliseconds. Overrun releases are skipped rather than busy-spinning to catch
  up. Maximum observed wall execution time (acquisition through shared publish),
  maximum release lateness and missed releases are reported. These are observed
  diagnostics, not WCET proofs. Metrics are published one cycle later.
- Calibration rejects nonfinite samples, any known-level axis deviation >1.5
  m/s^2, and per-axis variance >0.04 (m/s^2)^2. These candidate bounds are NOT
  measured acceptance limits. Stationary tilted calibration is intentionally
  rejected instead of subtracting tilt as bias. This is one-pose bias
  calibration, not six-pose scale/misalignment calibration.
- Priority-inheritance kernel mutex guards a single copied fixed-point snapshot
  and shared fault byte, including all read/modify/write operations. Task-only
  APIs, no local-DI-only protection, I2C/network/printing outside the mutex.
  All participants must use these APIs; they do not protect unrelated old
  globals or callbacks automatically. ISR producers must defer updates to tasks.
- IMU owns system fault bit 2. Unavailable startup, init/read/calibration errors
  and stale data set the summary. Three consecutive successful post-calibration
  processing samples clear it. Candidate stale threshold 100 ms. Consumers must
  check flags and freshness; stale/invalid values are never encoded as 0-degree
  level/idle. Freshness is evaluated when a consumer reads/encodes the snapshot,
  not by an independent hard real-time watchdog. A sensor read blocked in the
  underlying I2C driver still depends on that driver's timeout.
- A failed-read/long-gap recovery resets the incomplete hump, velocity and
  filters before consuming new data, retaining calibration and historical
  completed results. Read recovery retries existing configured hardware; a
  power-cycled sensor needing register reconfiguration may require a board reset.
- Hump completion total and rising-impact total persist in local reports, so
  local consumers can compare modulo-32-bit counter deltas rather than rely
  on one-sample pulses. The minimal MQTT frame deliberately carries only
  pitch/hump/validity/fault/sequence/age. It does not deliver every intermediate
  terrain state or impact to MQTT; add event counters to the final team schema
  if remote event delivery is required.
- Internal monitor/report hump states (2 bits), motion enum (3 bits) and
  booleans (1 bit each) are compact local C fields. They are never raw-dumped
  over MQTT. Float processing/calibration accumulators are retained because
  quantizing the estimator is a separate numerical error decision.
- Shared exported continuous values use fixed-point integers with documented
  units; a separate explicit mask/shift codec supplies the proposed compact
  measurement byte. No compiler struct layout or native byte order is used
  on wire. The six-bit pitch choice is a candidate team-review compromise.
- A length-taking MQTT publisher supports embedded zero bytes, bounded output,
  MQTT variable remaining length and transmit error returns. Existing text
  publisher delegates to it; existing command receive behavior is unchanged.
- PC decoder rejects malformed/version-mismatched frames, handles unavailable
  values and reports stale/unknown communication after a candidate 2-second
  PC timeout. Retained packets do not establish live communication.

## Timing / ownership

`usermain` creates shared mutex and starts IMU (priority 8, 4096-byte stack)
and diagnostics (priority 14, 2048-byte stack), in addition to the original
motor(9), display(10), telemetry(11) tasks. Lower numbers are higher priorities
in this port. The local IMU priority 8 and SMP core-1 affinity are retained. The existing
PD motor controller (BASE_SPEED 32, KP 14, KD 10) is retained; the later PID
application from the other ZIP is not substituted. Measure real jitter and
stack headroom under load before agreeing a final schedule. Do not infer
100 Hz execution from the nominal release parameter alone. Diagnostics use
`tm_printf`, whose port may mask interrupts; turn down logging during timing
qualification. No claim of zero jitter or sub-microsecond locks is made.

Only the IMU task may use its private `buddy4_t` or `buddy4_get_report` pointer.
Consumers use `robot_shared_read_imu(now_us, &snapshot, &faults)` instead.
Other fault owners call `robot_shared_update_fault(owned_bits, active)` from a
task. It rejects attempts to modify reserved IMU bit 2. The kernel mutex uses
one of the configured four mutex slots; consider existing device/network needs.

## Data representation

| Field | Representation / valid range | Reason / invalid handling |
|---|---|---|
| Raw accelerometer/magnetometer and filters | Existing float processing | Maintain existing algorithm precision; no unvalidated fixed-point filter rewrite |
| Calibration sums | Existing double | Preserve accumulation precision across 200 samples |
| Internal hump/motion | 2 / 3 bits | Three hump / seven motion values |
| Internal booleans | One bit each | Local storage only; compiler layout not a protocol |
| Shared pitch | int16 centidegrees, -9000..9000 | Processing export retains fine resolution; software validity separate |
| Shared roll | int16 centidegrees, -18000..18000 | Includes both signs |
| Shared heading | uint16 centidegrees, 0..35999 | Circular heading |
| Shared turn rate | int16 tenths degree/s, -7200..7200 | Existing algorithm clamps to +/-720 degree/s |
| Shared acceleration | uint16 milli-g | Existing +/-4g per-axis configuration; not proof of impact reliability |
| Shared heights | int16 mm | Signed experimental current height, completed/maximum; saturating export |
| Local timestamps | uint64 microseconds | Same uptime domain as hardware timer, avoid 32-bit 71-minute wrap |
| Local counters / timing maxima | uint32 | Diagnostic counters wrap modulo 2^32; maxima saturate |
| Shared state/events | One byte | Hump[1:0], motion[4:2], impact[5], completion pulse[6] |
| Status / system fault | One byte each | Explicit masks; summary does not contain detailed fault causes |
| MQTT pitch/hump | Six pitch + two hump bits | Coverage/precision trade-off documented below |

Sixteen-bit exported numeric containers are chosen for simple bounded task
interfaces, not a claim that every spare representational bit has been removed.
The team must still reconcile the final firmware-wide minimum-bit table; this
change implements the Buddy 4 finite-state packing and compact MQTT slice.

## Dedicated `robocar/imu` payload (8 bytes, QoS0)

| Byte | Meaning |
|---|---|
| 0 | Version 1 |
| 1 | Pitch code in bits 7..2; hump state in bits 1..0 |
| 2 | Validity/status flags below |
| 3 | Shared system fault mask; IMU = bit 2 |
| 4..5 | Low 16 bits of sample sequence, big endian; modulo 65536 |
| 6..7 | Sample age in whole ms, big endian; 65534 saturated, 65535 unknown |

Pitch codes 0..60 map to -90 + 3*code degrees. Codes 61/62 mean below/above
range; 63 unavailable. Hump 0 idle / 1 climbing / 2 descending / 3 unavailable.
Rounding has maximum 1.5-degree codec error (not sensor error). State and pitch
are read from the same snapshot; quantization can make a displayed angle look
below the full-precision climbing threshold. No silent saturation to valid
endpoints for out-of-range input. Invalid reports encode byte 1 as 0xFF.

Flag bits: 0 valid, 1 calibrated, 2 stale, 3 initialization error,
4 read/processing error, 5 calibration rejected, 6 previous cycle overrun,
7 height experimental. Flag 7 is always set; height is not a validated output.

This eight-byte IMU payload is intentionally NOT a claim that the entire robot
fits into eight bytes. The existing `robocar/telemetry` JSON and text commands
remain to preserve other buddies' interfaces. Whole-robot binary commands,
final fault-bit assignments beyond IMU and broker runtime provisioning belong
to the team integration work, not completed by this Buddy 4 change.

## Verification actually performed

Host environment: Linux, native cc, strict C11 with warnings as errors.

- Existing simulated IMU processing tests pass (calibration, tilt/hump
  transitions including aborted climb, heading changes and impact hold).
- Exhaustive -9000..9000 centidegree codec check for each of the three states:
  decoded error <=150 centidegrees. All 256 code combinations checked.
- Startup/unknown, stale boundary, future timestamp, out-of-range, capacity
  rejection and explicit byte-vector tests pass.
- Four-thread host mutex model, 20,000 iterations per producer/reader, checks
  coherent sequence-associated snapshots, independent fault updates, stale
  transitions and fault recovery. This is NOT an on-target SMP/ISR stress test.
- Real runtime + processing compiled against simulated kernel/sensor checks
  initialization retry, failed calibration, read error, three-sample recovery,
  and deliberate 25 ms overrun accounting. No physical sensor was simulated as
  an accuracy reference.
- MQTT framing preserves 0x00/0xFF and checks output bounds and MQTT remaining
  lengths over 127. PC decoder checks all codes and malformed frames.
- Application/runtime/MQTT source passes host syntax checks with lightweight
  kernel stubs. Actual ARM compilation/linking and Pico operation NOT verified.

Measured native ABI sizes (bytes):

| Object | Uploaded baseline | Revised |
|---|---:|---:|
| buddy4_report_t | 56 | 48 |
| imu_monitor_t | 128 | 120 |
| buddy4_t | 264 | 248 |
| New shared snapshot | absent | 56 |

The compact field is 1 byte and its metadata-bearing payload is 8 bytes.
`mqtt_build_publish` produces a 23-byte MQTT QoS0 packet for `robocar/imu` with
an eight-byte payload (excludes TCP/IP/Wi-Fi). The old application sent no IMU
payload, so this is an added feature, not a measured before/after IMU network
saving. Total firmware RAM may INCREASE because of two task stacks (6144 bytes
requested), shared state, buffers, code and kernel objects. Host ABI savings
must not be claimed as RP2040 linked-RAM savings. Capture target linker sizes
and equivalent workload timing before and after the integration on your Mac.

## Remaining hardware / team work

1. Build/link the real firmware, then verify I2C, known-level calibration and
   the physical 90-degree axis mapping. Record expected vs measured angles.
2. Log init failure, sensor unavailable, read failure/recovery and delayed
   consumer behavior. Agree allowed motor response to IMU failure; runtime
   faults currently invalidate reports, they do not issue automatic motor stops.
3. Test on-target concurrent fault writers/snapshot readers under SMP using
   the actual kernel APIs. Test task timing, lock delay, diagnostic effects,
   stack headroom and full network load, including underlying I2C timeouts.
4. Capture actual encoded bytes and PC results over MQTT, including 0x00.
   Existing raw TCP receive parsing and lwIP callback/task serialization are
   inherited integration risks; host framing tests do not validate the stack.
5. Motors off/on interference tests and controlled physical impact/hump tests.
   A valid bus transaction does not establish magnetic validity or tilt accuracy.
   Magnetometer is configured 75 Hz while processing is nominally 100 Hz;
   heading-derived rate still inherits held samples, noise and interference.
6. Acceleration-integration height is retained and marked experimental. Pitch
   plus encoder distance is NOT implemented: this baseline supplies no encoder
   distance interface. Agree signed distance/timestamps and validate chassis
   geometry/slip first. No invented encoder values or height accuracy results.
7. Resolve remaining team-level code/report differences separately. This ZIP
   still has the original network-based motor gates and direct MQTT motion
   command callbacks. It does not establish network-independent navigation.

## Tribunal document wording

Keep frozen Version A/B as historical evidence, unless your lecturer explicitly
requests corrections there. In Version C record this as post-meeting
implementation and list the actual host evidence above plus remaining target
checks. Do not claim completed hardware timing/accuracy, system-wide binary
migration or measured total RAM savings. The six-bit 3-degree pitch proposal
requires team acceptance; changing it means updating both codec and decoder
and their tests/version together.

## Local checkout reconciliation

Your uploaded diff reconstructs exactly to app_main.c Git blob
`e1586f72764595c4eb917a00cd009255c57660c4` and .gitignore blob
`ef9e5633ac7041fc19ae6448a69cfcf44043220a`. Those edits already contained an
IMU task. This update removes that task/helpers/static instance and uses the
new runtime instead, avoiding duplicate acquisition or calibration. Existing
motor PD behavior, network/run gates and other local task behavior are kept.
The install helper saves the reviewed edits as a commit on a timestamped local
backup branch before creating the integration branch. Unreviewed changes
are rejected before backup/copy. It does not force-push or stage credentials.
