#ifndef BUDDY4_DATA_H
#define BUDDY4_DATA_H
#include <stdbool.h>
#include <stdint.h>
/* Local status byte: software validity, not a measured accuracy guarantee. */
#define IMU_VALID          UINT8_C(0x01)
#define IMU_CALIBRATED     UINT8_C(0x02)
#define IMU_STALE          UINT8_C(0x04)
#define IMU_INIT_ERROR     UINT8_C(0x08)
#define IMU_READ_ERROR     UINT8_C(0x10)
#define IMU_CAL_ERROR      UINT8_C(0x20)
#define IMU_OVERRUN        UINT8_C(0x40)
#define IMU_HEIGHT_EXPERIMENTAL UINT8_C(0x80)
#define FAULT_IMU_FAIL     UINT8_C(0x04) /* shared system mask bit 2 */
#define IMU_STALE_US       UINT64_C(100000) /* candidate: ten 10 ms periods */
#define IMU_PERIOD_US      UINT64_C(10000)
#define IMU_PERIOD_MS      10U
#define IMU_RECOVERY_SAMPLES 3U
/* Explicitly packed state byte: hump [1:0], motion [4:2], impact [5],
 * completion pulse [6]; bit 7 reserved. No compiler bitfield layout on wire. */
typedef struct {
    uint64_t timestamp_us;
    uint32_t sequence;
    uint32_t completed_humps;
    uint32_t impact_count; /* rising edges; consumers use counter deltas */
    uint32_t read_errors;
    uint32_t deadline_misses;
    uint32_t max_execution_us;
    uint32_t max_release_lateness_us;
    int16_t pitch_cd;       /* centidegrees, -9000..9000 */
    int16_t roll_cd;        /* centidegrees, -18000..18000 */
    uint16_t heading_cd;    /* centidegrees, 0..35999 */
    int16_t turn_ddps;      /* tenths of degree/s, -7200..7200 */
    uint16_t acceleration_mg;
    int16_t current_height_mm;
    int16_t last_height_mm;
    int16_t maximum_height_mm;
    uint8_t state;
    uint8_t flags;
} buddy4_snapshot_t;
/* Copy and evaluate freshness; invalid snapshots never encode as level/idle. */
void buddy4_apply_freshness(buddy4_snapshot_t *s, uint64_t now_us);
#endif
