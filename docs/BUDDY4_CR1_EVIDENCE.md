# Buddy 4 — Change Requirement 1 evidence

**Scope:** Buddy 4 (IMU) application data only. The project-wide representation
table, wire format and measurement method are in [MINIMUM_BITS.md](MINIMUM_BITS.md);
this record adds the Buddy 4 roll-led height (KINc) and odometry-tracker fields,
and the before/after measurements for the Buddy 4 minimum-bit correction
("Option B", 14 November 2026). Teammate records are not re-assessed here.

**Before / after:** "Before" is the source reviewed as `8d22752`. "After" is the
same source with Option B applied to five Buddy 4 files: `imu_monitor.h`,
`buddy4_utk.h`, `buddy4_utk.c`, `buddy4_odometry.h` and
`tests/test_buddy4_roll_height.c`. `imu_monitor.c`, the KINc algorithm,
thresholds, filters, hump state machine, encoder validation and the 10 ms
scheduler are unchanged.

**Later change (not part of Change Requirement 1):** after this record, on
14 November 2026, the heading tilt-compensation formula in `imu_monitor.c` was
corrected. It changes no record, field width, linked static RAM or message
measured here, but it changes flash size (−40 B full system, −48 B IMU-only) and
the firmware images. The measurements and hardware results below remain those of
the Option B images; current images and results are in
[BUDDY4_IMPLEMENTATION.md](BUDDY4_IMPLEMENTATION.md).

| Official evidence requirement | Section | Result |
|---|---|---|
| Application-data representation table with valid ranges and minimum bit widths | 1 | 12 over-wide Buddy 4 fields narrowed to their minimum; 16 kept with stated reasons |
| Measured before/after RAM comparison | 2 | 0 bytes saved by Option B (record sizes and linked static RAM unchanged) |
| Measured before/after message-size comparison | 3 | No change to any message (135-byte frame, 11-byte heartbeat) |
| Correctness and performance evidence | 4 | Host tests and traces equivalent; flash +264 / +280 B; hardware results with one unresolved full-system timing observation |

## 1. Representation: valid ranges and minimum bits

Minimum width follows [MINIMUM_BITS.md](MINIMUM_BITS.md): `ceil(log2(M+1))` for
`0..M`, and the smallest two's-complement width for a signed range. Bit widths and
positions were confirmed in the debug information of both linked firmware images.

### Fields narrowed by Option B (12)

| Record.field | Valid range / unit | Before | After = minimum |
|---|---|---:|---:|
| `imu_monitor_config_t.roll_track_width_mm` | 0 (roll height off), 1..400 mm accepted; above 400 every sample is rejected. Firmware sets 111. | 16 | 9 |
| `imu_monitor_config_t.kinc_imu_height_mm` | 0, or 10..300 mm; any other value disables KINc (never rejects a sample). Firmware sets 135. | 16 | 9 |
| `imu_kinc_t.stage1_q8`, `stage2_q8` | ±4,608,000 (centidegrees × 256, wrapped by the filter) | 32 each | 24 signed each |
| `imu_kinc_t.tau_us` | 0 before first use, else 31,932..174,904 µs (z = 10..300 mm) | 32 | 18 |
| `imu_kinc_t.filter_height_mm` | 0 (filter stopped), or 10..300 mm | 16 | 9 |
| `imu_kinc_result_t.height_um` | 0, or at most 282,843 µm (400 mm × sin 45°) | 32 | 19 |
| `imu_kinc_result_t.peak_ms` | `peak_us / 1000`, at most 4,294,967 ms | 32 | 23 |
| `imu_kinc_result_t.imu_height_mm` | Copy of the 9-bit IMU-height setting | 16 | 9 |
| `imu_kinc_result_t.entry_sign` | −1, 0 (unknown), +1 | 8 | 2 signed |
| `imu_kinc_result_t.status` | Seven status values, 0..6 (checked at build time) | 8 | 3 |
| `buddy4_odometry_tracker_t.initialized` | Boolean | 8 | 1 |

### Configuration safety (narrowing without wrap)

- The only production writers of the two 9-bit settings are `buddy4_init()`, using
  compile-time constants through `imu_monitor_config_set_roll_track_width_mm()`
  and `imu_monitor_config_set_kinc_imu_height_mm()`. `imu_monitor_update()` takes
  the configuration as `const`. No MQTT, GUI, flash or sensor value reaches them.
- Build-time checks reject a wheel spacing outside 1..400 mm and an IMU height
  outside 10..300 mm (tested: 0, 401, 522, 600 and 9, 301, 522, 65535 fail to build).
- The setters store any value above 511 as 511, which is out of range for both
  fields, so an oversized value is still rejected (spacing) or disabled (height)
  instead of wrapping (for example 522 → 10 or 600 → 88).
- A direct assignment that bypasses the setters is caught for constants (clang
  error, arm-gcc `-Woverflow` warning) but not for runtime variables. No such
  assignment exists in production code.

### Fields kept at their width

| Record.field | Range / reason | Bits |
|---|---|---:|
| `imu_kinc_t.window_start_us` | 64-bit hardware microsecond timestamp (project policy) | 64 |
| `imu_kinc_t.peak_us`; `imu_kinc_t.max_dt_us`, `imu_kinc_result_t.max_dt_us`; `imu_kinc_result_t.duration_ms` | Bounded without sample gaps (at most 15,050,000 µs / 50,000 µs / 15,050 ms), but full 32-bit values are reachable after gaps (wrap or saturation). Narrowing needs a new saturation contract, which Option B does not change. | 32 each |
| `imu_kinc_result_t.sequence` | Copy of the wrapping hump-result sequence | 32 |
| `imu_kinc_t.peak_cd`, `imu_kinc_result_t.peak_cd` | ±18,000 centidegrees; the state copy must stay addressable | 16 signed |
| `imu_kinc_t.samples`, `imu_kinc_result_t.samples` | Saturating 0..65,535 counter | 16 |
| `imu_kinc_t.entry_sign`, `step_z_changed`, `window_tracked`, `window_gap` | Already minimal | 2 / 1 / 1 / 1 |
| `buddy4_odometry_tracker_t.right_invalid` | Copy of the shared driver's 16-bit counter, including its 65535 marker | 16 |
| `buddy4_odometry_tracker_t.discontinuities` | Saturating counter (project policy) | 32 |
| `buddy4_odometry_tracker_t.left_invalid` | **Not narrowed by decision.** Zeroed at start-up and unused by Buddy 4 (right-encoder-only odometry); kept at the driver's 16-bit width so the left-encoder interface is unchanged. | 16 |

Other Buddy 4 fields (orientation, hump, height, calibration, snapshot) are in
the "Integer IMU and experimental height" table of [MINIMUM_BITS.md](MINIMUM_BITS.md).

## 2. RAM: measured before / after

### Option B: zero bytes saved

| Measurement | Before | After |
|---|---:|---:|
| `imu_monitor_config_t` / `imu_kinc_result_t` / `imu_kinc_t` / odometry tracker | 36 / 28 / 72 / 12 B | 36 / 28 / 72 / 12 B |
| `imu_monitor_t` / `buddy4_t` (full system; IMU-only image) | 248 / 384 (400) B | 248 / 384 (400) B |
| Static main RAM, full system (`.data` + `.bss` + vector table) | 67,324 B | 67,324 B |
| Static main RAM, IMU-only image | 25,096 B | 25,096 B |

Record sizes come from Arm GCC 15.3.Rel1 `sizeof` symbols and the linked images'
debug information; static RAM uses the rule in `tools/verify_firmware.py` (allocated
sections in 0x20000000..0x2003FFFF). The narrowed fields stay inside the same
32-bit bit-field containers and alignment, so no record shrinks. Reordering members
would save RAM (estimated up to 28 bytes for these records) but was not adopted.

### Project scalar-reference comparison (not an Option B saving)

`tools/measure_representation.py` compares each record with a copy whose
bit-field widths are removed. Its current output for the Buddy 4 records:

| Record | Scalar reference | Actual | Reported difference |
|---|---:|---:|---:|
| `imu_monitor_config_t` | 76 (72 before Option B) | 36 | 40 (36 before) |
| `imu_monitor_t` | 352 (336 before) | 248 | 104 (88 before) |
| `buddy4_t` | 576 (552 before) | 384 | 192 (168 before) |
| `imu_sample_t` / `buddy4_snapshot_t` / `buddy4_report_t` | 72 / 120 / 88 | 56 / 72 / 48 | 16 / 48 / 40 (unchanged) |

The larger reference values after Option B are an artefact of the method: removing
`: 9` turns each narrowed field into a 32-bit `unsigned int`, whereas the field was
`uint16_t` before. The actual records did not change. These rows describe the
same-feature bit-field packing of the whole Buddy 4 record, not a historical
baseline and not an Option B saving.

Compared with the earlier Team Main IMU records (in the `validation/representation*`
files until their 14 November regeneration), `buddy4_t` grew from 168 to 384 bytes because
Buddy 4 added features (hump results, KINc, diagnostics). No net Buddy 4 RAM
reduction against Team Main is claimed.

## 3. Message size: measured before / after

| Message | Before | After |
|---|---:|---:|
| Full-system status frame | 1075 bits / 135 B (5 padding bits) | same |
| Heartbeat | 84 bits / 11 B | same |
| Commands (status, scan, IMU calibration / rate, map, auto scan) | 1 / 2 B | same |
| Diagnostic frames | 17..48 B | same |
| Buddy 4 share of the status frame | 245 bits (187 from the IMU snapshot, 58 calibration status) | same |

Measured by `tools/measure_representation.py` on both source trees (identical wire
and diagnostic field inventories) and by comparing the built full-system objects:
164 of 168 objects are identical, including every MQTT, codec, telemetry and
teammate object; only the four Buddy 4 objects differ. KINc per-crossing details
are console-only and are not transmitted. Option B does not change any message.

The project's same-field comparison (golden frame: 135 B binary versus 2,162 B
compact JSON, 93.76 % smaller, transport headers excluded) is unchanged by Option B
and is a representation comparison, not a measured traffic reduction. The 8-byte
Buddy 4 codec is a legacy test format, not the live telemetry path.

## 4. Correctness and performance

### Host regression (macOS clang, `-std=c11 -Wall -Wextra -Wpedantic -Werror -O2`)

| Suite | Before | After |
|---|---|---|
| Buddy 4 programs (`test-buddy4` target, layout report, IMU decoder) | 24 / 24 pass | 24 / 24 pass |
| All 56 listed host programs | 53 pass, 3 not built | 53 pass, 3 not built |

The three programs not built are teammate tests (`test_barcode_capture`,
`test_buddy1_network`, `test_buddy1_network_manual`) whose sources do not compile
with macOS clang. The failure is identical before and after. Outputs are
byte-identical apart from one added line from the new configuration boundary test.

### Behaviour equivalence

- All monitor fields were logged after 1,010,929 `imu_monitor_update()` calls
  across 13 Buddy 4 test programs. Twelve programs are identical before and
  after. In `test_buddy4_roll_height`, the only differences are the documented
  read-back below (276 samples) and the new test's extra samples. Hump states,
  classifications, heights, KINc filter values and statuses are identical.
- Documented difference: an IMU height above 511 now reads back as 511 (still
  disabled) in the configuration, the KINc result and the console.
- The new test checks selected IMU heights and wheel spacings from 0 to 70,000,
  including every range boundary: out-of-range values stay disabled or rejected.

### Code size and execution cost

- Flash (`.text`): full system 438,140 → 438,404 B (+264); IMU-only 126,469 →
  126,749 B (+280).
- Added work is bit-field shift/mask code: about 128 Thumb instructions, at most
  about 256 cycles (≈ 2 µs at 125 MHz, ≈ 0.02 % of the 10 ms period) if all ran
  in one cycle. This is a static bound from the disassembly, not a measurement.

### Hardware (operator-reported, Option B firmware, 10 mm hump)

| | IMU-only image | Full system, run 1 | Full system, run 2 (latest) |
|---|---|---|---|
| Completed crossings reported | 3 / 3 | 1, reported over MQTT | 7 mm; then, after a manual recalibration, 11 mm |
| Heights (experimental) | 9.71, 12.03, 10.23 mm | not recorded | 7 mm, then 11 mm; maximum completed height updated from 7 to 11 mm |
| Recalibration | none | none | triggered manually from the dashboard between the two crossings (200 samples) |
| Missed releases | 0 | 2, already counted when the 82.2 s capture started; no increase during it | 0 |
| Maximum lateness | not reported | not reported | 1,109 µs |
| Maximum execution | 2,642 µs (26 % of the period) | **13,865 µs, longer than the 10 ms period** | 4,862 µs (49 % of the period) |
| IMU read errors | 0 | 0 | 0 |
| MQTT / dashboard | not used | connected and operational | used for the recalibration command |

Before Option B, the IMU-only image recorded 3/3 crossings at 10.52–10.56 mm with
zero missed releases. Option B gives identical results for identical samples
(above), so differences between runs come from the physical crossings and the
sensor state, and none of these values is an accuracy claim. In run 2, the 7 mm and
11 mm results bracket a manual recalibration; this record does not attribute the
change to the recalibration.

**Timing.** The firmware's "execution" value is the elapsed time from the start of
processing to after the shared-snapshot publication, so it includes preemption by
higher-priority tasks and mutex waiting, not only Buddy 4 computation. Execution,
lateness and missed releases are since-boot totals, and runtime recalibration is
processed inside the same 10 ms task. Any cycle that finishes more than 10 ms after
its release adds a missed release, so run 2 (zero missed releases) had no
over-period cycle from boot to the reading.

**Unresolved observation (run 1).** The 13,865 µs maximum and the two missed
releases most likely happened before the run-1 capture started. Their cause was not
established. Run 2 showed no recurrence; this is not evidence that the cause has
been removed. No full-system capture of the pre-Option-B image under the same
conditions exists for comparison. Option B's added work (at most about 2 µs) cannot
by itself account for a 3.9 ms overrun.

## Reproduction

Run from a copy of the repository, writing output outside it:

```bash
python3 tools/measure_representation.py --compiler <path to arm-none-eabi-gcc> --output-dir <folder outside the repository>
python3 tools/measure_buddy4.py --compiler <path to arm-none-eabi-gcc>
bash tools/test_buddy4.sh
```

These are software measurements. Physical height accuracy, stack high-water and
full-system scheduling remain hardware questions.
