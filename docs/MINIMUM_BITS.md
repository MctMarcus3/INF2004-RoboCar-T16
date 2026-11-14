# CSC16 minimum-bit representation and measured storage

Current two-stage scan instructions: [Coarse and fine scan](TWO_STAGE_SCAN.md). Automatic-scan, calibration and command-feedback instructions: [Auto scan and calibration guide](AUTO_SCAN_AND_CALIBRATION.md).

Change Requirement 1 applies to CSC16. It covers application state, sensing,
faults, shared snapshots, inter-task messages and transmitted data. It does not
make a one-bit C field occupy one byte or make an aligned structure equal the
sum of its meaningful bits. This document describes the integrated five-buddy
application; older telemetry and isolated test programs are not the active
full-system protocol.

For an unsigned range `0..M`, the smallest width is `ceil(log2(M+1))`.
For a direct signed C field, select the smallest two's-complement width containing
both endpoints. For a biased wire field, use `ceil(log2(max-min+1))` and validate
before removing the bias. These contracts retain useful range and precision;
quantization precision is not a claim of physical sensor accuracy.

The complete mechanically extracted inventory is
[representation_fields.csv](../validation/representation_fields.csv), including
private anonymous structs copied from the actual C sources. It records each
member's C type, bit width, array size and declared range/unit. The inventory
currently contains 436 members in 40 measured records. It includes task-lifetime
local scan, line-filter and button state, rather than auditing header types only.

## State, control, sensor and message contracts

| Application data | Declared range / precision | Meaningful bits |
|---|---|---:|
| Boolean run, validity, calibrated, safety, link, scan and publication flags | 0/1 individually | 1 each |
| Robot action | Seven actions | 3 |
| Navigation state | Nine assessment states plus three optional manual states | 4 |
| Start readiness blockers | Fourteen independent conditions, each 0/1 | 14 on wire |
| Scan result / valid profile-ray count | Eight result states / 0..13 valid medians | 3 / 4 |
| Acoustic chord availability / stopped diagnostic ownership | Individual flags, independent of physical width calibration | 1 each |
| Navigation ownership generation | Full-range wrapping generation; checked under mutex at publication | 32 |
| Line state | Unknown, on track, left, right, lost, junction | 3 |
| Wi-Fi phase | Seven connection phases | 3 |
| Wi-Fi elapsed seconds | Full uint32 millisecond difference / 1000, maximum 4294967 | 23 |
| Offline phase and stop reason | Four phases / seven reasons | 2 / 3 |
| Offline countdown and restart display | Saturating 0..7 seconds / 0..15 restarts | 3 / 4 |
| Motion request mode | Stop, speed, distance, turn | 2 |
| Measured/target signed wheel speeds | -1000..1000 tenths cm/s; resolution 0.1 cm/s | 11 each |
| Base/manoeuvre speed magnitude | 0..1000 tenths cm/s; motion requests require nonzero | 10 |
| Internal motor command | Signed -100..100 percent, sign gives direction | 8 each |
| Distance / turn request | -60000..60000 mm / -3600..3600 tenths degree | 17 / 13 |
| PID gains | 0..65.535, step 0.001 | 16 each |
| PID output bounds / previous error / integral contribution | +/-100000 milliunits / +/-200000 milliunits / +/-100000000 microunits | 18 / 19 / 28 |
| Encoder A/B level | Four quadrature states | 2 per wheel |
| Encoder transition totals | Full-range wrapping uint32, without assuming encoder resolution | 32 per wheel |
| Invalid transitions / consecutive bad samples | Saturating 0..65535 / 0..3 | 16 / 2 per wheel |
| Odometry position | Signed full-range boot-relative millimetres; saturating | 32 per wheel |
| Odometry division remainder | +/-(uint32 calibration-1), at most +/-4294967294 | 33 signed per wheel |
| Code39 symbol | 39 supported symbols plus NONE sentinel | 6 |
| Barcode element index / stored width | 0..9 / 0..200000 us or um, consistent units per symbol | 4 / 18 |
| Code39 action table | Implicit symbol index; seven actions per symbol | 3 per symbol |
| Ultrasonic return | 0 unavailable, 1..400 cm; resolution 1 cm | 9 |
| Servo/closest return angle | 0..180 degrees; resolution 1 degree | 8 |
| Acoustic apparent span | 0..800 cm; does not establish true physical obstacle width | 10 |
| Thirteen-ray scan visit mask / ray index | One visited bit per ray / 0..13 including terminal index | 13 / 4 |
| Scan phase / median count / attempts / consecutive failures | 0..3 / 0..3 / 0..5 / 0..3 | 2 / 2 / 3 / 2 |
| Navigation stage / reacquisition confirmations | 0..7 stage including terminal / 0..4 samples | 3 / 3 |
| Bypass offset | Body width / 2 + 200 mm; configured body 50..500 mm gives 225..450 mm | 9 |
| Filtered line pair / stable-sample counter / marker hold | Two binary levels / 0..2 samples / 0..10 ticks | 2 / 2 / 4 |
| Local start/stop debounce count | 0..4 samples and separate held flag | 3 + 1 each |
| Runtime Wi-Fi authentication | Open or WPA2 personal | 1 |
| USB collected-line length | 0..1151 bytes before termination, bounded 1152-byte buffer | 11 |
| MQTT accumulated command bytes | 0..2 | 2 |
| Diagnostic opcode / symbol / mapping action | Three supported operations / Code39 symbol / seven actions | 2 / 6 / 3 |
| Telemetry period offset | Milliseconds minus 100, range 0..9900 | 14 |

Raw PWM remains internal actuator/debug state and is excluded from full-system
MQTT, following the tribunal decision. The compact command protocol changes
diagnostics, telemetry rate or the symbol mapping; it never remotely starts,
stops or drives the robot. The motion request is shared under the state mutex.
Its measured C record is 12 bytes including sequence and ABI padding.

The valid ultrasonic range remains a declared software acceptance range, pending
hardware characterization. An invalid return is separate from the no-echo
fault. Physical width validity remains false pending geometric calibration.

## Integer IMU and experimental height

| Quantity | Range / unit | Meaningful bits |
|---|---|---:|
| Acceleration input / X/Y bias | -4096..4096 mg, including negated endpoint | 14 each |
| Z acceleration bias | -5096..3096 mg after removal of gravity | 14 |
| Magnetic input and calibration offset | Common signed-axis contract -65536..65535 mG; offset setter clamps | 17 each |
| Calibration sum | At most 65535 samples times +/-4096 mg | 29 signed each |
| Calibration squared sum | At most 65535 times 4096 squared | 40 unsigned each |
| Calibration sample count | 0..65535, further samples rejected | 16 |
| Pitch / roll / heading | +/-9000 / +/-18000 / 0..35999 centidegrees | 15 / 16 / 16 |
| Turn rate | +/-7200 tenths degree/s | 14 |
| Corrected acceleration norm / forward acceleration | 0..14188 / +/-8191 mg | 14 / 14 |
| Gravity-subtracted vertical acceleration | -1000..13188 mg, stored as direct signed value | 15 |
| Hump state / motion event | Three hump states / eight events including incomplete hump | 2 / 3 |
| Internal height / peak | +/-1000000 / 0..1000000 micrometres | 21 / 20 |
| Published current / last and maximum height | +/-1000 / 0..1000 mm | 11 / 10 each |
| Integration velocity | Bounded +/-500000000 micrometres/s | 30 |
| Filter weights | 0..1000 thousandths | 10 each |
| Pitch / roll thresholds | 0..9000 / 0..18000 centidegrees | 14 / 15 |
| Turn / acceleration / norm thresholds | 0..7200 / 0..8191 / 0..14188 | 13 / 13 / 14 |
| Hump duration limit / elapsed time | 0..65535 ms, direct uint16 (firmware sets 15000) / 0..65534999 us (stored only below the limit) | 16 / 26 |
| Level-abort setting / level wait | 0..4095 ms / 0..4095000 us | 12 / 22 |
| Maximum sample interval | 100..50000 us, direct uint16 numeric value | 16 |
| Collision hold setting | Full configurable 0..65535 ms | 16 |
| Height-valid / source | Availability boolean / the IMU task always publishes 1, the encoder-gated estimate (pitch plus encoder, or KINc roll for a one-wheel crossing); 0 is reserved for the unselected acceleration path | 1 / 1 |
| Shared IMU state | Hump2 + event3 + impact1 + completion1 | 7 |
| Shared IMU flags | Eight defined validity/calibration/stale/error/overrun/experimental flags | 8 |
| Last / maximum height validity, active crossing, latched kernel fault | Booleans in the shared snapshot; local console only | 1 each |
| Current crossing peak height | 0..1000 mm; local console only | 10 |
| Hump result sequence / incomplete count / kind / reason | Wrapping counter / saturating counter / three kinds / six reasons | 32 / 32 / 2 / 3 |
| KINc wheel-centre spacing / IMU height settings | 0 off, 1..400 mm accepted, above 400 rejects every sample (firmware 111) / 0 or 10..300 mm, other values disable KINc (firmware 135); both build-time checked and stored through saturating setters | 9 / 9 |
| KINc two-stage roll filter | ±4,608,000 centidegrees × 256 | 24 signed each |
| KINc time constant / filter height | 0, or 31,932..174,904 µs / 0 or 10..300 mm | 18 / 9 |
| KINc crossing result: height / peak time / IMU height / entry side / status | 0..282,843 µm / 0..4,294,967 ms / copy of the 9-bit setting / −1, 0, +1 / seven statuses | 19 / 23 / 9 / 2 / 3 |
| KINc window start / peak offset, largest interval, duration / sequence | 64-bit µs timestamp / reach the full 32-bit range after sample gaps / wrapping copy | 64 / 32 each / 32 |
| Buddy 4 odometry tracker: initialized / right and left invalid counts / discontinuities | Boolean / copies of the driver's 16-bit counters (left unused by Buddy 4, kept by decision) / saturating | 1 / 16 each / 32 |

The KINc and tracker rows reflect the Buddy 4 minimum-bit correction of 14 November
2026 ("Option B"), which narrowed twelve over-wide fields in place. It changed no
record size, linked RAM or message: **0 bytes saved**. Field-by-field ranges and the
before/after measurements are in [BUDDY4_CR1_EVIDENCE.md](BUDDY4_CR1_EVIDENCE.md).

Direct signed internal fields use the minimum width for their signed numeric
contract. For asymmetric ranges this can exceed an offset-coded information
bound: vertical acceleration is 15 signed bits; an offset codec could represent
its accepted interval in 14 bits at additional conversion cost. No claim is made
that every arithmetic representation is a globally optimal entropy encoding.
Wire values use explicit biases where defined. Fixed-point operations widen
products/divisions before range checking; narrowed persistent results remain
bounded. The application no-floating-point guard covers `app_program`.

Crossings are detected only with fresh right-encoder odometry. A pitch-led
crossing's height uses body pitch and wheel path length; a roll-led (one-wheel)
crossing's height uses the KINc roll estimate times the provisional 111 mm wheel
spacing. Acceleration integration remains in the source but neither firmware
image selects it. Both images publish the selected estimate and mark it
unavailable rather than substituting another estimate. All height results are
experimental. Millimetre resolution, numerical unit tests and packed storage do
not establish physical height accuracy or remove wheel slip/body geometry effects.

The shared IMU snapshot (`buddy4_snapshot_t`) is internal storage, not a
message. Its current RP2040 ARM size is **72 bytes**, measured by the script
below and matching the debug information of both linked images. Its declared
member widths total 494 bits; the other 82 bits are bitfield-container and
alignment padding (the 64-bit timestamp gives the record 8-byte alignment). The
earlier 56-byte value is the Team Main record, reproduced with the same script.
Buddy 4 added last/maximum height validity, the current crossing peak (10 bits),
active-crossing and latched-fault bits, and a 12-byte hump result (sequence,
incomplete count, kind and reason). The two validity bits fit existing spare
bits; the remaining members need one new 32-bit bitfield container plus the hump
result, exactly 16 bytes. These members serve only Buddy 4's local console
diagnostics. The owner task publishes, and each reader copies, the whole record
under the priority-inheritance snapshot mutex. The 72 bytes are not claimed to
be the smallest possible ordering of these members.

Minimum-bit widths apply to the individual fields in the table above, not to the
record total, and the C layout is never transmitted. Of the 1075-bit (135-byte)
full status frame, Buddy 4 supplies **245 bits**: 187 derived from the snapshot
(flags, pitch, roll, heading, turn rate, hump state, motion event, three heights,
age, crossing and impact counters, height validity and source) and 58 bits of
calibration status held in RobotState. The shared five-bit fault mask and
start-blocker field also report IMU conditions but are not counted here. Read
errors, deadline misses, execution/lateness and acceleration magnitude travel
only in the separate diagnostic packet. The snapshot members Buddy 4 added are
not transmitted.

## Fault ownership and concurrency

The active system mask has five meaningful bits: motor stall, encoder, IMU,
no echo and Wi-Fi loss. Unknown fault bits are rejected. Line loss and invalid
or stale sensor data also have explicit state/validity fields; they are not
silently represented as an all-clear mask. The IMU flag byte separately uses all
eight bits. The five-bit C fault record still occupies four ABI bytes.

Shared packed writes use priority-inheritance task mutexes. RobotState and
shared IMU publications are copied under their respective locks. All members
of an ultrasonic distance/validity/angle publication are updated together.
Only owner tasks access private packed monitor/scan/filter state. C bitfields
are never used for concurrent ISR/task read-modify-write exchange.

Encoder IRQ publication uses atomic counters plus an epoch retry for a coherent
pair. Barcode IRQ records use single-producer/single-consumer release/acquire
indices. USB provisioning uses a bounded single-producer/single-consumer ring.
The network task receives copied snapshots under the bridge mutex and bounded
one/two-byte commands through a kernel message buffer. Only the pinned radio
owner calls lwIP, DNS and MQTT APIs. Network failure does not gate autonomous
navigation.

The measured atomic byte, half-word and word containers are 1, 2 and 4 bytes.
Their meaningful subranges cannot be implemented with unsafe atomic C
bitfields: barcode FIFO indices need 5 bits in atomic bytes, USB indices need
11 in atomic half-words, telemetry period needs 14 in an atomic half-word, and
ultrasonic phase/enable need 2/1 in atomic bytes. The motor pair occupies one
atomic 16-bit word containing two signed 8-bit commands. Full-range epoch,
sequence, session and diagnostic counters preserve their atomic integer width.
Ultrasonic acquisition and authorization use full 32-bit generation tags so a
late ISR cannot commit an echo from a revoked/cancelled acquisition as a new
measurement. Perception rechecks the live authorization at publication too.

Hardware registers, MMIO masks, GPIO numbers, ROM ABI arguments, kernel IDs,
pointers and object sizes retain framework or hardware-required widths.
Full hardware microsecond timestamps retain 64 bits. Millisecond timers use
uint32 modular subtraction; event/error counters explicitly wrap or saturate.
Immutable peripheral/geometry lookup tables reside in flash. Temporary loop
indices and widened arithmetic work values use C integer promotion rules;
the inventory audits retained application records, not every compiler temporary.

Network identifiers and credentials are bounded byte strings, not quantized
sensor values. RuntimeProfile is 504 bytes including terminators and ABI
padding. Its scalar-reference size is also 504 bytes. This is deliberately
reported as zero byte saving rather than implying the authentication bit saves
RAM. Validated profiles are saved only by explicit USB `ROBOSAVE`, through the
two-slot CRC storage module. Flash storage records are versioned byte formats;
sonar acquisition enable is a boot default for the operator-confirmed wiring,
not a persisted claim of electrical verification. Optional local USB overrides
remain session-only.

## Reproducible measured ARM storage

Run from the repository root, with Python 3 and the ARM compiler installed:

```powershell
python tools/measure_representation.py --compiler "$env:USERPROFILE\.pico-sdk\toolchain\15_2_Rel1\bin\arm-none-eabi-gcc.exe"
```

The script compiles isolated header copies to ARM assembly. Actual GCC `.size`
symbols measure `sizeof` and alignment for Cortex-M0+, GNU C11, Thumb, soft
float and the Pico/µT-Kernel SMP headers. The controlled scalar reference removes
only `: N` bitfield widths; it preserves member order, scalar base types, arrays,
strings and nested records. This is a measured same-feature per-record
comparison, **not a historical firmware baseline**. No active application source
or firmware build output is changed.

| Record | Scalar reference bytes | Current ARM bytes | Bytes saved |
|---|---:|---:|---:|
| RobotState | 416 | 192 | 224 |
| MotionRequest / MotionPlan | 28 / 32 | 12 / 20 | 16 / 12 |
| NavigationCore | 60 | 24 | 36 |
| ObstacleProfile / scan task state | 36 / 44 | 8 / 8 | 28 / 36 |
| BarcodeDecoder | 44 | 24 | 20 |
| EncoderCounter / EncoderReading | 12 / 12 | 8 / 12 | 4 / 0 |
| MotionFeedback | 96 | 80 | 16 |
| PIDConfig / PIDController | 16 / 12 | 16 / 8 | 0 / 4 |
| IMU sample / monitor configuration | 72 / 76 | 56 / 36 | 16 / 40 |
| IMU calibration / monitor | 48 / 352 | 40 / 248 | 8 / 104 |
| IMU snapshot / report | 120 / 88 | 72 / 48 | 48 / 40 |
| IMU sensor/monitor/config/report/odometry aggregate | 576 | 384 | 192 |
| TerrainHeight | 80 | 56 | 24 |
| RuntimeProfile | 504 | 504 | 0 |
| Buddy1Link / network owner state | 20 / 28 | 8 / 4 | 12 / 24 |
| RobotCommand | 24 | 8 | 16 |
| Buddy4CalibrationStatus | 32 | 8 | 24 |
| Optional MQTT bench control state (not linked in assessment) | 20 | 12 | 8 |
| Line history / local button state | 20 / 16 | 4 / 4 | 16 / 12 |
| BarcodeEdge / five-bit fault record | 16 / 4 | 16 / 4 | 0 / 0 |
| Diagnostic field descriptor | 12 | 8 | 4 |
| Diagnostic queue indices/count | 12 | 4 | 8 |
| Diagnostic previous-state/change flags | 24 | 8 | 16 |

All 40 results, including unchanged legacy/helper records and optional bench state, are in
[representation.csv](../validation/representation.csv). **Do not sum this table**:
aggregates contain other listed records and actual instance counts differ.
ABI padding explains the measured zero-saving rows. The 33-bit encoder
remainder correction also leaves MotionFeedback at 80 bytes.

The four IMU rows were re-measured on 14 November 2026 after the Buddy 4
minimum-bit correction (Option B), with this script (Arm GNU Toolchain 15.3.Rel1,
output written outside the repository); records outside Buddy 4 measured unchanged.
**Option B saved no RAM:** every actual size in the "Current" column is the same as
before it. Only the scalar reference grew (configuration 72 → 76, monitor 336 → 352,
aggregate 552 → 576), because removing `: 9` turns a narrowed field into
a 32-bit `unsigned int` where it used to be `uint16_t`. The larger differences in
those rows are therefore an artefact of the reference, not a saving. The unlisted
driver record `lsm303dlhc_t` grew from 8 to 24 bytes for failure diagnostics, with
zero scalar-reference difference. The committed `validation/representation*`
files were regenerated with this script on 14 November 2026; only the seven Buddy 4
records changed in them. Their compiler metadata now identifies Arm GNU Toolchain
15.3.Rel1 instead of the earlier team toolchain (15.2.Rel1).
Sizes use the full-system profile; the IMU-only image adds a second odometry
tracker, and its debug information records a 400-byte `buddy4_t`.

The scalar-header experiment leaves explicitly packed arrays unchanged. Separate
controlled array comparisons use the smallest addressable scalar able to store
one value:

| Array | Scalar equivalent | Packed | Meaningful / zero padding bits |
|---|---:|---:|---:|
| 13 ultrasonic returns | 26 bytes (`uint16_t[13]`) | 15 bytes | 117 / 3 |
| Nine barcode widths | 36 bytes (`uint32_t[9]`) | 21 bytes | 162 / 6 |
| 39 implicit-symbol action mappings | 39 bytes (`uint8_t[39]`) | 15 bytes | 117 / 3 |

The linked firmware's actual static RAM, image hash and flash reservation are
measured separately in [firmware_manifest.json](../validation/firmware_manifest.json).
The measurement snapshot used here records 66956 bytes of static main RAM out
of 262144, leaving 195188 before dynamic kernel allocations, plus the separate
8192-byte core1 stack SRAM region. This is current-image link evidence, not a
runtime free-heap, stack high-water or timing measurement. There is no claimed
whole-firmware before/after RAM saving because a feature-equivalent complete
scalar-reference firmware was not built. `representation.json` records the
manifest hash/time used; rerun after relinking for an updated snapshot.

## Binary message evidence

The active full-system frame is **1075 meaningful bits = 135 bytes**, with five
checked zero padding bits. It retains the original 840-bit v3 prefix. The heartbeat is **84 meaningful bits = 11 bytes**, with four checked
zero padding bits. Both carry version3 in two bits, a simulator/hardware bit,
32-bit boot session and sequence/uptime fields. The full field offsets/widths
are mechanically exported to
[representation_wire_fields.csv](../validation/representation_wire_fields.csv)
from the C `robot_wire_fields.def` shared schema. Python codec tests ensure the
desktop schema agrees. C struct layout is never sent as a packet.

The frame includes motion targets/feedback/odometry, line/barcode state, all
defined faults, IMU orientation/events/experimental height, complete thirteen-ray
scan, validity bits and range/IMU/profile/line/motion ages. Ages saturate at
65535 ms; stale values remain visibly stale, not recent zero measurements.
Speeds are biased by 1000, pitch by 9000, roll by 18000, turn rate by 7200 and
current height by 1000. Full signed 32-bit odometry uses explicit two's complement.
Ranges, enum values, packet length and any padding are checked before use.

REQUEST_STATUS and REQUEST_SCAN each occupy one byte (opcode2 + diagnostic subcode1 + five zero bits). SET_TELEMETRY_RATE
occupies two bytes (opcode2 + offset14). MAP occupies two bytes (opcode2 +
symbol6 + action3 + five zero bits). The kernel command buffer has a 128-byte
budget and maximum message size two; it copies explicit lengths including
embedded zero bytes. The eight-byte decoded RobotCommand is not the transmitted
format. A legacy 26-byte codec remains for archived diagnostics/tests; the full
firmware publishes the current 135-byte feature frame.

For the shared full-protocol golden fixture, the same ordered raw field/value
object encoded as compact JSON is **2162 bytes**, versus **135 bytes** binary:
**93.81% less payload**. The script reproduces this result with compact JSON
separators. It is a controlled like-for-like representation comparison, not a
historical traffic capture. MQTT topics, packet headers, TCP/IP and Wi-Fi framing
are additional overhead and are excluded from both numbers.

## Validation and limits

The software evidence in [host-tests.json](../validation/host-tests.json) lists
the executed native and Python programs, including protocol cross-language
golden vectors, every 16-bit diagnostic word, every allowed telemetry period,
1000 random frame round trips, parser bounds/overflow recovery, concurrent
snapshot/IRQ-ring tests, encoder wrap/invalid feedback, PID limits, simulated
navigation, integer IMU reference cases, experimental height geometry and
torn-write/CRC/generation tests. Local Mosquitto/Qt simulator integration is
reported separately by the desktop test evidence. These tests do not reproduce
all real interrupt timing or radio/flash scheduling behavior.

ARM assembly measurements, a linked UF2 and host tests are software evidence.
Physical sensor ranges, echo voltage/pins, maximum encoder edge rate, PID tuning,
core scheduling/flash-save timing, stack high-water, motor response, compass
calibration, actual barcode geometry and height/profile accuracy remain hardware
tests. Packing alone does not establish those outcomes.

The optional [MQTT bench image](MQTT_MANUAL_TEST.md) extends the accepted transport
length to eleven bytes and its two length counters from two to four meaningful
bits. Its motion word contains opcode2, operation3, boot-session32, sequence16,
issue-time32 and three checked padding bits. Seven operations require three bits;
the retained direction also uses three bits and enable/received flags one each.
Default assessment commands/bridge remain one/two bytes. Extra manual navigation
states 9..11 fit the same four-bit field; the original v3 prefix stays 105 bytes; the feature frame is now128 bytes. The
measured private bench state is absent from the default linked image. Default
ABI inventory substitutes the compile-time length width with 2; the bench build
uses 4. Refer to the separate manifests for actual whole-image storage.


## Bounded diagnostic representation

The additional diagnostic protocol leaves the base105-byte prefix and11-byte
heartbeat unchanged. A110-bit header carries a fixed schema marker8, boot32,
independent sequence16, uptime32, kind4, severity2 and dropped16. Twelve typed
payloads use only their bounded field widths, including sonar centimetres9,
angle8, median count2, attempts3, signed PWM8, raw acceleration14 and raw magnetic
axes13 bits. The exact range/offset/size inventory is
[diagnostic_wire_fields.csv](../validation/diagnostic_wire_fields.csv).
Mechanical tests compare every C descriptor with its Python codec; final padding,
lengths, ranges and unused kind values are checked. Marker/header fields are
protocol overhead; diagnostic frames contain17–48 bytes.

The optional logger has32 fixed48-byte buffers (1536 bytes). This worst-case
allocation is intentionally separate from actual variable frame lengths. Queue
head/tail use5 bits and occupancy6; drop counters are saturating16-bit atomics,
each with a single producer owner. A poll-only priority-inheritance mutex protects
packed queue bytes/indices. Framework IDs and atomic storage use the required
addressable native containers. The three extra records are included in the
40-record ARM/reference comparison above. Static readonly field descriptors use
width6, signed minimum16 and maximum32 because the generic table covers widths
through32, lower bounds through-18000 and upper bounds throughUINT32_MAX.

Transient serializer validation/arithmetic uses native signed64-bit work values
to compare mixed signed and full-range uint32 inputs safely. These are not the
retained state, wire representation or inter-task queue; only validated packed
bytes cross the logging queue. Arithmetic/ABI workspace must not be described as
zero-cost packing. Runtime stack peaks remain a hardware measurement task.
The current ELF static increase is separately reported in
[diagnostic-overhead.json](../validation/diagnostic-overhead.json), not attributed
to representation savings alone.
# Local line-test addition (3 November 2026)

The separate line-test image uses navigation enum values 12–14 in the existing
four-bit state field. Full-system and manual values 0–11 are unchanged. This
needs no added wire bits: telemetry remains 1022 bits / 128 bytes. A mode-only
atomic uint32_t start clock is four bytes because it uses the full wrapping
millisecond range; the mutually exclusive test reuses the existing two-bit
offline phase and three-bit stop reason. No RobotState member or IPC container
was added. Static RAM for each real image is recorded in its firmware manifest;
the four-byte clock is an attributable allocation, not a claim that whole-image
RAM differs by exactly four bytes after linking/optimization.

## Targeted fine-scan revision 2 (supersedes revision-1 payload sizes)

| New value | Range / precision | Retained / wire bits |
|---|---|---:|
| `scan_targeted` | mission coarse + local fine versus detailed diagnostic | 1 |
| `fine_start_offset` | 0 absent; 1..101 encode first angle 30..130° | 7 |
| Fine medians F1–F5 | 0 unknown; 1..400 cm at 1 cm resolution | 5 × 9 = 45 |

Five fine angles derive from the first angle at fixed 5° steps, so no redundant
angle array is retained/transmitted. The six-byte retained array has three
checked zero padding bits. A uint32 per value would waste range bits; samples
remain packed across task snapshots and the radio bridge under existing locks.
Native counter/arithmetic workspace is not claimed as packed storage.

These **53 extra meaningful bits** extend 1022 to **1075 bits / 135 bytes**, with
five checked zero padding bits in the final wire byte. The bridge snapshot grows
from 128 to 135 bytes and retains a compile-time equality check against the
encoder. Heartbeat and command formats do not change. Feature tag 2 is checked
against exact length; revision 1 (128 bytes) remains readable with absent fine
fields. Reserved window offsets, distances above 400, nonzero padding and fine
returns without a window are rejected. Fine count and angle list are derived.

The current ARM ABI, scalar-reference RAM comparison and same-field binary/JSON
message-size measurements are regenerated in `validation/representation.json`
and the accompanying CSV inventories. Linked RAM is recorded separately per image;
it is not inferred from field-bit totals. Physical accuracy remains unmeasured.

Measured revision-2 values: **RobotState 192 bytes versus 416 bytes** in the
controlled scalar reference; **135 binary bytes versus 2162 compact JSON bytes**
for the same raw fields (93.76% smaller, excluding transport overhead). Static
main RAM is **67076 bytes full-system / 67092 bench / 67076 line-only**.

## Stage 3 profiling (same revision-2 wire/storage contract)

No additional retained member or wire bit is needed. `closest_distance_cm` (9
bits) and `closest_angle_deg` (8 bits) locate the sampled surface. In targeted
mode, `apparent_width_cm` (10 bits, 0..800 cm) now carries the uncalibrated
edge-midpoint estimate, gated by `apparent_width_available` (1 bit). In detailed
mode it retains its sampled-span meaning. `width_valid` stays false; local
targeted profiling does not set navigation-map validity or side clearances.

The pure Stage 3 computation uses at most ten transient 16-bit observations:
7-bit angle offset (0..120) and 9-bit range (0 unknown, 1..400 cm). It uses ten
native int32 values to sort projected depths, with Q15 fixed-point and int64
multiply/divide intermediates. This bounded arithmetic workspace is not retained
state, an IPC record or a claimed physical stack measurement. No floating-point
application code is introduced. Existing snapshot locks and the final scan
ownership check protect publication. The GUI derives x/y coordinates, sampling
brackets and model-centre coordinates from the same observations instead of
storing/transmitting redundant numeric fields. Telemetry remains **1075 bits /
135 bytes**; record and linked-image measurements are regenerated separately.
