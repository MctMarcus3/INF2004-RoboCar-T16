# Minimum-bit application data audit

Application representations use the declared range and resolution below. For a
contiguous range the required width is `ceil(log2(number_of_valid_values))`.
The requested speed range is ±100.0 cm/s at 0.1 cm/s resolution; PID gains cover
0–65.535 at 0.001 resolution. Stored application settings and the IMU processing
are integer/fixed-point; there are no floating-point types or literals in
`app_program`. Host numerical-reference tests and PC tools may use floating point.

## Motion, line sensing, and shared state

| Field | Valid range / representation | Meaningful bits |
|---|---|---:|
| Action | Seven action states | 3 |
| Wi-Fi phase | Seven phase states | 3 |
| Running/manual/Wi-Fi/MQTT/obstacle flags | Individual boolean fields | 1 each |
| Line sensors | Black/white | 1 each |
| Last barcode | 39 supported Code39 symbols plus NONE | 6 |
| Barcode action table | Implicit symbol index, seven possible actions | 3 per symbol |
| Base speed | 0–1000 tenths of cm/s | 10 |
| Measured and target wheel speed | -1000..1000 tenths of cm/s | 11 each |
| Motor command | -100..100 signed PWM percent; sign also gives direction | 8 each |
| Kp/Ki/Kd | Unsigned 0..65535, scale 0.001 | 16 each |
| PID previous error | ±200000 milliunits | 19 |
| PID integral contribution | ±100000000 microunits | 28 |
| PID history-valid flag | Boolean | 1 |
| Encoder A/B phase | 00, 01, 10, 11 | 2 per wheel |
| Encoder total | Full-range modulo-2^32 counter | 32 per wheel |
| Invalid transition count | Saturating 0..65535 | 16 per wheel |
| Consecutive samples with invalid transitions | Saturating 0..3; reset on clean sample | 2 per wheel |
| Encoder calibrated/valid flags | Individual booleans | 1 each |
| Ultrasonic distance | 0 unavailable, 1..400 cm | 9 |
| IPv4 address | Four octets; zero unavailable | 32 |
| Wi-Fi elapsed seconds | 32-bit millisecond difference divided by 1000 | 23 |
| Motion error history | -2..2 | 3 |
| Barcode pattern | Nine narrow/wide elements | 9 |
| Barcode pulse width | 501..199999 microseconds | 18 |
| Barcode element index | 0..9 | 4 |
| Display spinner | Four phases | 2 |

Encoder totals cannot be reduced to one or two bits: A/B states are two bits,
but the accumulated number of transitions is a different quantity. Full-range
wrapping totals avoid inventing an unknown counts-per-revolution limit.
Calibration constants cover the full uint32 range, with zero meaning uncalibrated.

The 39-symbol action table uses 117 bits in 15 bytes. Nine barcode pulse widths
use 162 bits in 21 bytes. Hardware pin numbers and register addresses are hardware
configuration, not wheel-direction or speed data; they do not need bitfield
variables. Peripheral registers must still be accessed at their hardware width.

## Fault ownership and synchronization

Five fault conditions share one five-bit system mask: stall (bit 0), encoder
(bit 1), IMU (bit 2), no echo (bit 3), Wi-Fi loss (bit 4). Owners may update their
bits without overwriting other owners. Reserved fault bits are rejected.
Separate IMU validity/diagnostic flags use their own fully defined eight-bit field.

`RobotState` and IMU publications use task mutexes across SMP cores. A C bitfield
write can modify adjacent bits, so those fields are never accessed from ISRs.
Encoder ISR/task exchange uses atomic full-range counters and a sequence snapshot.
The motor command pair uses two signed eight-bit values in an atomic 16-bit
container. MQTT connection status uses two meaningful bits in the smallest
addressable atomic byte; remaining bits are unused. These containers respect the
processor's atomic access granularity rather than performing unsafe bit writes.

## Integer IMU and hump estimation

| Quantity | Range / unit | Meaningful bits |
|---|---|---:|
| Input acceleration | ±4096 mg, includes axis-negation endpoint | 14 per axis |
| Input magnetic field | Integer milligauss from full signed register conversion | 17 per axis |
| Calibration sum | Up to 65535 samples at the acceleration bounds | 29 signed per axis |
| Calibration squared sum | Up to 65535 squared acceleration samples | 40 per axis |
| Calibration sample count | 0..65535, rejects additional samples | 16 |
| X/Y acceleration bias | ±4096 mg | 14 each |
| Z acceleration bias | -5096..3096 mg | 14 |
| Pitch | -9000..9000 centidegrees | 15 |
| Roll | -18000..18000 centidegrees | 16 |
| Heading | 0..35999 centidegrees | 16 |
| Turn rate | ±7200 tenths of degree/second | 14 |
| Corrected acceleration magnitude | 0..14188 mg | 14 |
| Corrected forward acceleration | ±8191 mg | 14 |
| Gravity-subtracted vertical acceleration | -1000..13188 mg | 15 |
| Hump state / motion event | Three / seven states | 2 / 3 |
| Collision/completion/initialization/sequence flags | Individual boolean fields | 1 each |
| Current hump height | ±1000000 micrometres internally | 21 |
| Peak height | 0..1000000 micrometres internally | 20 |
| Published current height | ±1000 mm | 11 |
| Published last / maximum height | 0..1000 mm | 10 each |
| Vertical integration velocity | Bounded ±500000000 micrometres/second | 30 |
| Filter weights | 0..1000 thousandths | 10 each |
| Hump duration limits | 0..4095 milliseconds | 12 each |
| Hump elapsed/wait time | Up to 4095000 microseconds | 22 each |

Angles use integer CORDIC and magnitudes use integer square root. Calibration
means/variance and trapezoidal height integration use widened integer products.
The calibration still requires a level, stationary vehicle. Height remains an
experimental accelerometer-only estimate; fixed-point conversion does not solve
drift or establish physical height accuracy. The existing 8-byte IMU telemetry
retains its coarser 3-degree pitch representation.

Counter/timestamp fields retain full-range integer widths where required: the
hardware timer is 64 bits, sequence/error/event counters have specified 32-bit
wrapping or saturating behavior, and wire sequence/age fields are 16 bits. Native
kernel IDs, pointers, buffer sizes, peripheral registers, and widened arithmetic
intermediates are not compact application-state fields. Widening a multiplication
to 64 bits before checking/storing a bounded result prevents overflow.

## Messages and measured storage

Vehicle telemetry is explicitly encoded, not a raw C struct: 202 meaningful bits,
rounded to 26 bytes with six checked zero padding bits. Speeds use an offset of
1000 in their 11-bit wire fields; PWM uses an offset of 100 in eight-bit fields.
Fields and bit order are documented by `robot_protocol.py:FIELDS` and tested
against a shared golden byte vector. IMU telemetry remains eight bytes on its
separate topic, with only five valid fault bits.

Commands use three opcode bits in one byte. MAP adds six symbol bits and three
action bits, for twelve meaningful bits in two bytes. Unused bits must be zero.
The inter-task command queue copies those one/two bytes using explicit lengths,
including the zero byte used for STOP. Its maximum message size fell from 64 to
2 bytes, and its buffer from 512 to 128 bytes. The bounded MQTT receive buffer is
64 bytes; transport headers/topic strings are separate from compact application
payloads.

C bitfield containers have ABI alignment/padding. They are not sent over MQTT.
Measured Cortex-M0+ GCC sizes (not Windows host sizes):

| Structure | Committed base | Current |
|---|---:|---:|
| RobotState | 84 bytes | 56 bytes |
| IMU report | 48 bytes | 32 bytes |
| IMU sample | 32 bytes | 24 bytes |
| IMU monitor | 120 bytes | 88 bytes |
| IMU sensor/monitor/config/report aggregate | 248 bytes | 168 bytes |
| IMU shared snapshot | 56 bytes | 56 bytes |

The immediately preceding working PID revision had added Ki, making RobotState
88 bytes before the encoder changes. Current state includes encoder counts,
validity, measured/target speeds, PWM, and separate wheel-controller gains.
The snapshot's narrower fields do not reduce its total ABI size because its
alignment and full-range diagnostic counters still occupy 56 bytes.
PID history is eight bytes per controller, including ABI padding; encoder counter
state is eight bytes per wheel. These figures exclude kernel objects, task stacks,
transport buffers and SDK/network state; they are not a whole-firmware RAM claim.

Offline test diagnostics use a two-bit phase (four states) and three-bit retained
stop reason (seven values) in the protected robot snapshot. They are local OLED
diagnostics and do not add fields to the binary telemetry frame.
Remaining delay uses three bits (0..7 seconds, saturating), restart count uses
four bits (0..15, saturating), and the last restart reason uses three bits. These
diagnostics expose countdown resets without weakening any motion prerequisites.

## Validation and remaining measurements

`make -C tests test` checks encoder direction/wrap, calibrated speed and invalid
feedback, PID timing and anti-windup, unequal-motor simulation, stall latching,
packed barcode mappings, binary commands/telemetry, TCP fragmentation, shared-state
concurrency, IMU state transitions and runtime fault recovery. The no-floating-point
guard scans application source. Host numerical tests cover 36001 CORDIC angle
references and 21420 three-dimensional IMU orientations. Maximum errors in that
orientation fixture were 0.06 degrees pitch, 0.11 roll and 0.21 heading; those are
test results, not sensor accuracy specifications or coverage of every orientation.

The SMP USB/Wi-Fi ARM firmware links and produces a UF2. Hardware calibration,
encoder polarity, maximum edge rate, interrupt latency, controller timing under
load, wheel response, and physical IMU/height accuracy still require measurements.
