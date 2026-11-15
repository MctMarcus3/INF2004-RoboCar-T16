#ifndef BUDDY4_DATA_H
#define BUDDY4_DATA_H
#include <stdbool.h>
#include <stdint.h>
#include "hump_result.h"
/* Local status byte: software validity, not a measured accuracy guarantee. */
#define IMU_VALID UINT8_C(0x01)
#define IMU_CALIBRATED UINT8_C(0x02)
#define IMU_STALE UINT8_C(0x04)
#define IMU_INIT_ERROR UINT8_C(0x08)
#define IMU_READ_ERROR UINT8_C(0x10)
#define IMU_CAL_ERROR UINT8_C(0x20)
#define IMU_OVERRUN UINT8_C(0x40)
#define IMU_HEIGHT_EXPERIMENTAL UINT8_C(0x80)
#define FAULT_IMU_FAIL UINT8_C(0x04) /* shared system mask bit 2 */
#define FAULT_MOTOR_STALL UINT8_C(0x01)
#define FAULT_ENCODER UINT8_C(0x02)
#define FAULT_NO_ECHO UINT8_C(0x08)
#define FAULT_WIFI_LOSS UINT8_C(0x10)
#define FAULT_ALL UINT8_C(0x1f)
#define IMU_STALE_US UINT64_C(100000) /* candidate: ten 10 ms periods */
#define IMU_PERIOD_US UINT64_C(10000)
#define IMU_PERIOD_MS 10U
#define IMU_RECOVERY_SAMPLES 3U
/* Initial persistence policy: ten failed acquisition attempts, nominally
 * 100 ms at 100 Hz. A healthy attempt resets the consecutive-failure count. */
#define IMU_READ_FAILURE_LIMIT 10U
/* Explicitly packed state byte: hump [1:0], motion [4:2], pickup or overturn [5],
 * completion pulse [6]; bit 7 reserved. No compiler bitfield layout on wire. */
typedef struct
{
    uint64_t timestamp_us;
    uint32_t sequence;
    uint32_t completed_humps;
    uint32_t impact_count; /* rising edges; consumers use counter deltas */
    uint32_t read_errors;
    uint32_t deadline_misses;
    uint32_t max_execution_us;
    uint32_t max_release_lateness_us;
    signed int pitch_cd : 15;     /* centidegrees, -9000..9000 */
    signed int roll_cd : 16;      /* centidegrees, -18000..18000 */
    unsigned int heading_cd : 16; /* centidegrees, 0..35999 */
    signed int turn_ddps : 14;    /* tenths of degree/s, -7200..7200 */
    unsigned int acceleration_mg : 14;
    signed int current_height_mm : 11; /* +/-1000 */
    unsigned int last_height_mm : 10;
    unsigned int maximum_height_mm : 10;
    unsigned int state : 7;
    unsigned int height_valid : 1;  /* separate from orientation validity */
    unsigned int height_source : 1; /* 0 acceleration, 1 pitch + encoders */
    unsigned int last_height_valid : 1;
    unsigned int maximum_height_valid : 1;
    unsigned int current_peak_height_mm : 10;
    unsigned int hump_active : 1; /* Local diagnostics only; no wire field. */
    unsigned int fault_latched : 1; /* Requires intentional board restart; local only. */
    hump_result_t hump_result;
    uint8_t flags;
} buddy4_snapshot_t;
/* Copy and evaluate freshness; invalid snapshots never encode as level/idle. */
void buddy4_apply_freshness(buddy4_snapshot_t *s, uint64_t now_us);
#endif
