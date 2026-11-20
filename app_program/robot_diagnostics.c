#include "robot_diagnostics.h"
#include "robot_time.h"
#include "robot_readiness.h"
#include "robot_hardware.h"
#include "obstacle_profile.h"
#include "ultrasonic.h"
#if ROBOT_ADAPTIVE_BYPASS
#include "avoid_logic.h"
#endif
#include <stdatomic.h>
#include <string.h>
typedef struct
{
    unsigned int bits : 6; /* 1..32 */
    int16_t minimum;
    uint32_t maximum;
} DiagnosticField;
#define F(bits, minimum, maximum) {bits, minimum, maximum}
static const DiagnosticField network_fields[] = {F(1, 0, 1), F(1, 0, 1), F(3, 0, 6),
                                                 F(32, 0, UINT32_MAX)};
static const DiagnosticField motor_fields[] = {
    F(11, -1000, 1000),  F(11, -1000, 1000), F(11, -1000, 1000),   F(11, -1000, 1000),
    F(8, -100, 100),     F(8, -100, 100),    F(32, 0, UINT32_MAX), F(32, 0, UINT32_MAX),
    F(16, 0, 65535),     F(16, 0, 65535),    F(1, 0, 1),           F(1, 0, 1),
    F(1, 0, 1),          F(1, 0, 1),         F(1, 0, 1),           F(32, 0, UINT32_MAX),
    F(32, 0, UINT32_MAX)};
static const DiagnosticField line_fields[] = {F(1, 0, 1),     F(1, 0, 1),      F(3, 0, 5),
                                              F(6, 0, 63),    F(16, 0, 65535), F(32, 0, UINT32_MAX),
                                              F(16, 0, 65535)};
static const DiagnosticField imu_fields[] = {
    F(8, 0, 255),         F(15, -9000, 9000),   F(16, -18000, 18000), F(16, 0, 35999),
    F(14, -7200, 7200),   F(14, 0, 14188),      F(7, 0, 127),         F(11, -1000, 1000),
    F(10, 0, 1000),       F(10, 0, 1000),       F(1, 0, 1),           F(1, 0, 1),
    F(32, 0, UINT32_MAX), F(32, 0, UINT32_MAX), F(32, 0, UINT32_MAX), F(32, 0, UINT32_MAX),
    F(16, 0, 65535)};
static const DiagnosticField navigation_fields[] = {
    F(4, 0, 15),     F(3, 0, 6),      F(1, 0, 1),      F(1, 0, 1),
    F(1, 0, 1),      F(5, 0, 31),     F(14, 0, 16383), F(32, 0, UINT32_MAX),
    F(16, 0, 65535), F(16, 0, 65535), F(16, 0, 65535)};
static const DiagnosticField sonar_raw_fields[] = {F(8, 0, 180), F(2, 0, 3), F(9, 0, 401),
                                                   F(3, 1, 5)};
static const DiagnosticField sonar_ray_fields[] = {F(8, 0, 180), F(2, 0, 3), F(9, 0, 400),
                                                   F(2, 0, 3), F(3, 1, 5)};
static const DiagnosticField sonar_profile_fields[] = {
    F(3, 0, 7),   F(4, 0, 13), F(9, 0, 400), F(8, 0, 180), F(10, 0, 800),   F(9, 0, 400),
    F(9, 0, 400), F(1, 0, 1),  F(1, 0, 1),   F(1, 0, 1),   F(16, 0, 65535), F(16, 0, 65535)};
static const DiagnosticField command_fields[] = {F(2, 0, 3), F(6, 0, 63), F(2, 0, 3),
                                                 F(16, 0, 65535)};
static const DiagnosticField statistics_fields[] = {F(6, 0, 32), F(16, 0, 65535)};
static const DiagnosticField imu_raw_fields[] = {
    F(14, -4096, 4096), F(14, -4096, 4096), F(14, -4096, 4096), F(13, -2089, 2089),
    F(13, -2089, 2089), F(13, -2089, 2089), F(1, 0, 1)};
#undef F
static const DiagnosticField imu_event_fields[] = {
    {8, 0, 255}, {7, 0, 127}, {32, 0, UINT32_MAX}, {32, 0, UINT32_MAX}};
static const DiagnosticField body_ray_fields[] = {
    {16, 0, 65535}, {5, 0, 30}, {11, -900, 900}, {12, -2000, 2000},
    {12, -2000, 2000}, {16, 0, 35999}, {9, 0, 401}, {2, 0, 3}, {3, 1, 5}};
static const DiagnosticField body_state_fields[] = {
    {1, 1, 2}, {3, 0, 7}, {4, 0, 13}, {16, 0, 65535}, {5, 0, 31},
    {5, 5, 31}, {9, 50, 400}, {10, 100, 750}, {17, 0, 120000}};
static const DiagnosticField edge_probe_fields[] = {
    {16, 0, 65535}, {12, 1, 4095},
    {9, 0, 401}, {9, 0, 401}, {9, 0, 401}, {9, 0, 401},
    {9, 0, 401}, {9, 0, 401}, {9, 0, 401}, {9, 0, 401},
    {9, 0, 401}, {9, 0, 401}, {9, 0, 401}, {9, 0, 401}};
static const DiagnosticField *const schemas[] = {NULL,
                                                 network_fields,
                                                 motor_fields,
                                                 line_fields,
                                                 imu_fields,
                                                 navigation_fields,
                                                 sonar_raw_fields,
                                                 sonar_ray_fields,
                                                 sonar_profile_fields,
                                                 command_fields,
                                                 statistics_fields,
                                                 imu_raw_fields,
                                                 imu_event_fields,
                                                 body_ray_fields,
                                                 body_state_fields,
                                                 edge_probe_fields};
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))
static const uint8_t schema_counts[] = {0,
                                        COUNT(network_fields),
                                        COUNT(motor_fields),
                                        COUNT(line_fields),
                                        COUNT(imu_fields),
                                        COUNT(navigation_fields),
                                        COUNT(sonar_raw_fields),
                                        COUNT(sonar_ray_fields),
                                        COUNT(sonar_profile_fields),
                                        COUNT(command_fields),
                                        COUNT(statistics_fields),
                                        COUNT(imu_raw_fields),
                                        COUNT(imu_event_fields),
                                        COUNT(body_ray_fields),
                                        COUNT(body_state_fields),
                                        COUNT(edge_probe_fields)};
_Static_assert(COUNT(schemas) == COUNT(schema_counts), "Diagnostic schema/count mismatch");
static atomic_int queue_mutex;
/* Set by the telemetry snapshot while a bench width sweep runs, so the radio
 * carries every sonar ping instead of routine IMU/line records. */
static atomic_uchar quiet_for_sweep;
static atomic_uchar quiet_for_probe; /* width probe running: its records first */
static atomic_uint boot_session;
static atomic_ushort dropped[DIAG_OWNER_COUNT];
static uint8_t packets[ROBOT_DIAGNOSTIC_QUEUE][ROBOT_DIAGNOSTIC_BYTES];
static struct
{
    unsigned int head : 5;
    unsigned int tail : 5;
    unsigned int used : 6;
} queue;
static uint16_t event_sequence;
static uint32_t snapshot_due, imu_due, forward_due, line_due;
static uint32_t last_humps, last_impacts;
static uint16_t last_barcode_sequence;
static uint16_t last_profile_sequence;
static struct
{
    unsigned int nav : 4;
    unsigned int faults : 6; /* five faults plus uninitialized sentinel63 */
    unsigned int line : 3;
    unsigned int imu_flags : 8;
    unsigned int imu_state : 7;
    unsigned int link : 5; /* flags2+phase3, sentinel31 unused by valid phases */
} previous = {.nav = 15U, .faults = 63U, .line = 7U, .link = 31U};
static void put(uint8_t *out, unsigned *at, uint32_t value, unsigned width)
{
    for (unsigned bit = 0; bit < width; ++bit, ++*at)
    {
        if (value & (UINT32_C(1) << bit))
        {
            out[*at / 8U] |= (uint8_t)(1U << (*at % 8U));
        }
    }
}
static uint32_t get(const uint8_t *p, unsigned at, unsigned width)
{
    uint32_t value = 0;
    for (unsigned bit = 0; bit < width; ++bit)
    {
        value |= ((uint32_t)(p[(at + bit) / 8U] >> ((at + bit) % 8U)) & 1U) << bit;
    }
    return value;
}
static size_t packet_size(unsigned kind)
{
    if (!kind || kind >= COUNT(schemas))
    {
        return 0;
    }
    unsigned bits = ROBOT_DIAGNOSTIC_HEADER_BITS;
    for (unsigned i = 0; i < schema_counts[kind]; ++i)
    {
        bits += schemas[kind][i].bits;
    }
    return (bits + 7U) / 8U;
}
size_t robot_diagnostics_encode(unsigned kind, unsigned severity, uint32_t session,
                                uint16_t sequence, uint32_t now, uint16_t losses,
                                const int64_t *values, size_t count,
                                uint8_t out[ROBOT_DIAGNOSTIC_BYTES])
{
    size_t size = packet_size(kind);
    if (!out || !values || !size || size > ROBOT_DIAGNOSTIC_BYTES || count != schema_counts[kind] ||
        severity > DIAG_ERROR || !session)
    {
        return 0;
    }
    for (unsigned i = 0; i < count; ++i)
    {
        if (values[i] < schemas[kind][i].minimum || values[i] > (int64_t)schemas[kind][i].maximum)
        {
            return 0;
        }
    }
    if (kind == DIAG_LINE && values[3] >= 39 && values[3] != 63)
    {
        return 0;
    }
    memset(out, 0, ROBOT_DIAGNOSTIC_BYTES);
    unsigned at = 0;
    put(out, &at, ROBOT_DIAGNOSTIC_MAGIC, 8);
    put(out, &at, session, 32);
    put(out, &at, sequence, 16);
    put(out, &at, now, 32);
    put(out, &at, kind, 4);
    put(out, &at, severity, 2);
    put(out, &at, losses, 16);
    for (unsigned i = 0; i < count; ++i)
    {
        put(out, &at, (uint32_t)(values[i] - schemas[kind][i].minimum), schemas[kind][i].bits);
    }
    return size;
}
bool robot_diagnostics_init(void)
{
    if (atomic_load(&queue_mutex) > 0)
    {
        return false;
    }
    T_CMTX spec = {0};
    spec.mtxatr = TA_INHERIT;
    ID id = tk_cre_mtx(&spec);
    if (id <= 0)
    {
        return false;
    }
    atomic_store(&queue_mutex, id);
    return true;
}
void robot_diagnostics_set_session(uint32_t session)
{
    atomic_store(&boot_session, session);
}
static void drop(unsigned owner)
{
    uint16_t value = atomic_load(&dropped[owner]);
    if (value < UINT16_MAX)
    {
        atomic_store(&dropped[owner], (uint16_t)(value + 1U));
    }
}
void robot_diagnostics_publish_failed(void)
{
    drop(DIAG_RADIO_OWNER);
}
uint16_t robot_diagnostics_dropped(void)
{
    unsigned sum = 0;
    for (unsigned i = 0; i < DIAG_OWNER_COUNT; ++i)
    {
        sum += atomic_load(&dropped[i]);
    }
    return sum > UINT16_MAX ? UINT16_MAX : (uint16_t)sum;
}
bool robot_diagnostics_log(unsigned owner, unsigned kind, unsigned severity, uint32_t now,
                           const int64_t *values, size_t count)
{
    if (owner >= DIAG_OWNER_COUNT)
    {
        return false;
    }
    if (atomic_load(&quiet_for_sweep) && kind != DIAG_SONAR_RAW && kind != DIAG_SONAR_PROFILE &&
        kind != DIAG_COMMAND && kind != DIAG_NETWORK && kind != DIAG_MOTORS && kind != DIAG_NAVIGATION)
    {
        return true; /* deliberately suppressed, not a queue drop */
    }
    /* While the width probe runs, the queue overflowed (18 Nov: thousands of
     * drops) and most probe records were lost: keep only commands (the probe
     * records) and network status until it finishes. */
    if (atomic_load(&quiet_for_probe) && kind != DIAG_COMMAND && kind != DIAG_NETWORK)
    {
        return true;
    }
    uint32_t session = atomic_load(&boot_session);
    ID id = atomic_load(&queue_mutex);
    if (!session || id <= 0)
    {
        return false;
    }
    if (tk_loc_mtx(id, TMO_POL) != E_OK)
    {
        drop(owner);
        return false;
    }
    size_t size = 0;
    if (queue.used < ROBOT_DIAGNOSTIC_QUEUE)
    {
        size = robot_diagnostics_encode(kind, severity, session, event_sequence++, now,
                                        robot_diagnostics_dropped(), values, count,
                                        packets[queue.head]);
    }
    if (size)
    {
        queue.head = (queue.head + 1U) % ROBOT_DIAGNOSTIC_QUEUE;
        ++queue.used;
    }
    (void)tk_unl_mtx(id);
    if (!size)
    {
        drop(owner);
    }
    return size != 0;
}
size_t robot_diagnostics_take(uint8_t out[ROBOT_DIAGNOSTIC_BYTES], uint32_t now)
{
    ID id = atomic_load(&queue_mutex);
    if (!out || id <= 0 || tk_loc_mtx(id, TMO_POL) != E_OK)
    {
        return 0;
    }
    size_t size = 0;
    /* At most32 bounded copies, never an unbounded drain in the radio owner. */
    while (queue.used)
    {
        memcpy(out, packets[queue.tail], ROBOT_DIAGNOSTIC_BYTES);
        queue.tail = (queue.tail + 1U) % ROBOT_DIAGNOSTIC_QUEUE;
        --queue.used;
        if ((uint32_t)(now - get(out, 56, 32)) <= 10000U)
        {
            size = packet_size(get(out, 88, 4));
            break;
        }
        drop(DIAG_RADIO_OWNER);
    }
    (void)tk_unl_mtx(id);
    return size;
}
static uint16_t age(uint32_t now, uint32_t stamp)
{
    uint32_t value = robot_sample_age_ms(now, stamp);
    return !stamp || value > 65534U ? 65535U : (uint16_t)value;
}
void robot_diagnostics_command(uint32_t now, unsigned opcode, unsigned operation, unsigned outcome,
                               uint16_t sequence)
{
    int64_t values[] = {opcode, operation, outcome, sequence};
    (void)robot_diagnostics_log(DIAG_TELEMETRY_OWNER, DIAG_COMMAND,
                                outcome == 0 ? DIAG_INFO : DIAG_WARNING, now, values,
                                COUNT(values));
}
void robot_diagnostics_sonar_raw(uint32_t now, unsigned angle, unsigned phase, int cm,
                                 unsigned attempt)
{
    if (!phase && (int32_t)(now - forward_due) < 0)
    {
        return;
    }
    if (!phase)
    {
        forward_due = now + 1000U;
    }
    unsigned sample = cm == ULTRASONIC_NO_RETURN ? OBSTACLE_NO_RETURN :
        cm > 0 && cm <= 400 ? (unsigned)cm : 0U;
    int64_t values[] = {angle, phase, sample, attempt};
    (void)robot_diagnostics_log(DIAG_PERCEPTION_OWNER, DIAG_SONAR_RAW, DIAG_DEBUG, now, values,
                                COUNT(values));
}
void robot_diagnostics_sonar_ray(uint32_t now, unsigned angle, unsigned phase, unsigned cm,
                                 unsigned count, unsigned attempts)
{
    int64_t values[] = {angle, phase, cm, count, attempts};
    (void)robot_diagnostics_log(DIAG_PERCEPTION_OWNER, DIAG_SONAR_RAY,
                                cm ? DIAG_DEBUG : DIAG_WARNING, now, values, COUNT(values));
}
void robot_diagnostics_imu_raw(const imu_sample_t *sample)
{
    if (!sample)
    {
        return;
    }
    uint32_t now = (uint32_t)(sample->timestamp_us / 1000U);
    if ((int32_t)(now - imu_due) < 0)
    {
        return;
    }
    imu_due = now + 1000U;
    int64_t values[] = {sample->ax_mg,     sample->ay_mg,     sample->az_mg, sample->mx_mgauss,
                        sample->my_mgauss, sample->mz_mgauss, sample->valid};
    (void)robot_diagnostics_log(DIAG_IMU_OWNER, DIAG_IMU_RAW, DIAG_DEBUG, now, values,
                                COUNT(values));
}
#if ROBOT_BODY_SCAN
bool robot_diagnostics_body_ray(uint32_t now, const BodyScanRay *ray)
{
    int64_t values[] = {ray->run, ray->index, ray->target_ddeg, ray->left_mm, ray->right_mm,
        ray->heading_cd, ray->packed_cm, ray->valid_samples, ray->attempts};
    return robot_diagnostics_log(DIAG_PERCEPTION_OWNER, DIAG_BODY_RAY, DIAG_INFO, now, values, COUNT(values));
}
#endif
void robot_diagnostics_snapshot(uint32_t now, const RobotState *s, const buddy4_snapshot_t *imu,
                                uint8_t faults)
{
    if (!s || !imu)
    {
        return;
    }
#if ROBOT_WIDTH_SWEEP
    atomic_store(&quiet_for_sweep, (unsigned char)(s->sweep_active != 0U));
#endif
#if ROBOT_WIDTH_PROBE
    atomic_store(&quiet_for_probe, (unsigned char)(s->width_probe_active != 0U || s->bypass_active != 0U));
#endif
    bool due = (int32_t)(now - snapshot_due) >= 0;
    if (due)
    {
        snapshot_due = now + 1000U;
    }
    unsigned links = s->wifi_connected | (s->mqtt_connected << 1U) | (s->wifi_phase << 2U);
#if ROBOT_MQTT_MANUAL_TEST
    static uint32_t reported_stop_ms;
    static unsigned reported_stop_reason;
    static uint32_t stop_report_until;
    /* Use the reserved command-operation range for stop evidence. Periodic
     * retries cover snapshots arriving out of order after a broker reconnect. */
    uint32_t stop_age = now - s->manual_stop_ms;
    bool stop_changed = reported_stop_reason != s->manual_stop_reason ||
        reported_stop_ms != s->manual_stop_ms || previous.link != links;
    if (stop_changed) stop_report_until = now + 3000U;
    if (s->manual_stop_reason && (stop_changed || (due && (int32_t)(stop_report_until-now) > 0)))
        robot_diagnostics_command(now, 3U, 8U + s->manual_stop_reason, 3U,
                                  stop_age >= UINT16_MAX ? UINT16_MAX : (uint16_t)stop_age);
    reported_stop_reason = s->manual_stop_reason;
    reported_stop_ms = s->manual_stop_ms;
#elif !ROBOT_LINE_FOLLOW_TEST && !ROBOT_BODY_SCAN
    /* Mission stop evidence (12 Nov 2026) on the same command_outcome event:
     * operation 8 + watchdog/GP21 stop reason, 24 + sweep_reason when a
     * mission sweep ends, 40.. navigation fault. Each is repeated for 3 s so
     * a broker reconnect does not lose it. */
    static uint32_t reported_stop_ms, evidence_until;
    static unsigned reported_stop_reason;
    static uint8_t reported_nav_seq, reported_sweep_seq;
    bool changed = reported_stop_reason != s->manual_stop_reason || reported_stop_ms != s->manual_stop_ms ||
                   reported_nav_seq != s->nav_event_seq || reported_sweep_seq != s->sweep_event_seq;
    if (changed) evidence_until = now + 3000U;
    if (changed || (due && (int32_t)(evidence_until - now) > 0))
    {
        if (s->manual_stop_reason)
            robot_diagnostics_command(now, 3U, 8U + s->manual_stop_reason, 3U, (uint16_t)s->nav_event_seq);
        if (s->sweep_event_seq)
            robot_diagnostics_command(now, 3U, 24U + s->sweep_reason, 3U, s->sweep_event_seq);
        if (s->nav_event_seq)
            robot_diagnostics_command(now, 3U, s->nav_event, 3U, s->nav_event_seq);
    }
    reported_stop_reason = s->manual_stop_reason;
    reported_stop_ms = s->manual_stop_ms;
    reported_nav_seq = s->nav_event_seq;
    reported_sweep_seq = s->sweep_event_seq;
#if ROBOT_ADAPTIVE_BYPASS
    /* Adaptive bypass status on the same command_outcome event (operations
     * 33..39 and 57..59, value in the sequence field; avoid_logic.h). An item
     * is sent when it changes, and all of them once a second while a bypass
     * is running or has just ended, so a lost QoS 0 record is repaired. */
    static uint16_t avoid_sent[AVOID_OP_COUNT];
    static uint32_t avoid_until;
    static bool avoid_reported;
    uint16_t avoid_words[AVOID_OP_COUNT];
    uint8_t avoid_ops[AVOID_OP_COUNT];
    avoid_status_words(s, avoid_words, avoid_ops);
    bool avoid_busy = s->avoid_state != AV_IDLE && s->avoid_state != AV_DONE && s->avoid_state != AV_FAILED;
    if (avoid_reported && (avoid_busy || avoid_words[0] != avoid_sent[0] || avoid_words[1] != avoid_sent[1]))
        avoid_until = now + 5000U;
    if (!avoid_reported)
    {
        /* First snapshot after boot: the idle values are the baseline. */
        for (unsigned i = 0; i < AVOID_OP_COUNT; ++i) avoid_sent[i] = avoid_words[i];
        avoid_reported = true;
        if (!avoid_busy) avoid_until = now;
    }
    bool avoid_all = due && (int32_t)(avoid_until - now) > 0;
    for (unsigned i = 0; i < AVOID_OP_COUNT; ++i)
        if (avoid_all || avoid_words[i] != avoid_sent[i])
        {
            robot_diagnostics_command(now, 3U, avoid_ops[i], 3U, avoid_words[i]);
            avoid_sent[i] = avoid_words[i];
        }
#endif
#endif
    if (due || links != previous.link)
    {
        previous.link = links;
        int64_t values[] = {s->wifi_connected, s->mqtt_connected, s->wifi_phase, s->ip_addr};
        (void)robot_diagnostics_log(DIAG_TELEMETRY_OWNER, DIAG_NETWORK, DIAG_INFO, now, values,
                                    COUNT(values));
    }
#if ROBOT_BODY_SCAN
    if (due)
    {
        int64_t body_values[] = {body_scan_profile[0], s->body_scan_phase, s->body_scan_reason,
            s->body_scan_run, s->body_scan_index, BODY_RAYS, body_scan_profile[5], body_scan_profile[1],
            s->body_scan_elapsed_ms};
        (void)robot_diagnostics_log(DIAG_TELEMETRY_OWNER, DIAG_BODY_STATE, DIAG_INFO,
            now, body_values, COUNT(body_values));
    }
#endif
    bool motors_due = due;
#if ROBOT_MQTT_MANUAL_TEST
    static uint32_t manual_feedback_due;
    motors_due = due || (s->manual_override && (int32_t)(now - manual_feedback_due) >= 0);
    if (motors_due)
        manual_feedback_due = now + 250U;
#endif
    if (motors_due)
    {
        int64_t motors[] = {s->left_target_dcms,
                            s->right_target_dcms,
                            s->left_speed_dcms,
                            s->right_speed_dcms,
                            s->left_pwm,
                            s->right_pwm,
                            s->left_encoder_count,
                            s->right_encoder_count,
                            s->left_encoder_invalid,
                            s->right_encoder_invalid,
                            s->motor_stopped,
                            s->motion_busy,
                            s->motion_failed,
                            s->encoder_valid,
                            s->encoder_calibrated,
                            s->motion_deadline_misses,
                            s->motion_max_execution_us};
        (void)robot_diagnostics_log(DIAG_TELEMETRY_OWNER, DIAG_MOTORS, DIAG_DEBUG, now, motors,
                                    COUNT(motors));
    }
    if (due)
    {
        int64_t orientation[] = {imu->flags,
                                 imu->pitch_cd,
                                 imu->roll_cd,
                                 imu->heading_cd,
                                 imu->turn_ddps,
                                 imu->acceleration_mg,
                                 imu->state,
                                 imu->current_height_mm,
                                 imu->last_height_mm,
                                 imu->maximum_height_mm,
                                 imu->height_valid,
                                 imu->height_source,
                                 imu->read_errors,
                                 imu->deadline_misses,
                                 imu->max_execution_us,
                                 imu->max_release_lateness_us,
                                 age(now, (uint32_t)(imu->timestamp_us / 1000U))};
        (void)robot_diagnostics_log(DIAG_TELEMETRY_OWNER, DIAG_IMU,
                                    imu->flags & IMU_VALID ? DIAG_DEBUG : DIAG_WARNING, now,
                                    orientation, COUNT(orientation));
        ID id = atomic_load(&queue_mutex);
        unsigned used = 0;
        if (id > 0 && tk_loc_mtx(id, TMO_POL) == E_OK)
        {
            used = queue.used;
            (void)tk_unl_mtx(id);
        }
        int64_t stats[] = {used, robot_diagnostics_dropped()};
        (void)robot_diagnostics_log(DIAG_TELEMETRY_OWNER, DIAG_STATISTICS, DIAG_INFO, now, stats,
                                    COUNT(stats));
    }
    if (due || ((s->line_state != previous.line || s->barcode_sequence != last_barcode_sequence) &&
                (int32_t)(now - line_due) >= 0))
    {
        previous.line = s->line_state;
        last_barcode_sequence = s->barcode_sequence;
        line_due = now + 100U;
        int64_t line[] = {s->line_left,
                          s->line_right,
                          s->line_state,
                          s->last_barcode,
                          s->barcode_sequence,
                          s->barcode_dropped_edges,
                          age(now, s->line_timestamp_ms)};
        (void)robot_diagnostics_log(DIAG_TELEMETRY_OWNER, DIAG_LINE, DIAG_DEBUG, now, line,
                                    COUNT(line));
    }
    if (due || imu->flags != previous.imu_flags || imu->state != previous.imu_state ||
        imu->completed_humps != last_humps || imu->impact_count != last_impacts)
    {
        previous.imu_flags = imu->flags;
        previous.imu_state = imu->state;
        last_humps = imu->completed_humps;
        last_impacts = imu->impact_count;
        int64_t event[] = {imu->flags, imu->state, imu->completed_humps, imu->impact_count};
        (void)robot_diagnostics_log(
            DIAG_TELEMETRY_OWNER, DIAG_IMU_EVENT,
            (imu->state & (1U << 5)) || !(imu->flags & IMU_VALID) ? DIAG_WARNING : DIAG_INFO, now,
            event, COUNT(event));
    }
    if (due || s->nav_state != previous.nav || faults != previous.faults)
    {
        previous.nav = s->nav_state;
        previous.faults = faults;
        int64_t navigation[] = {s->nav_state,
                                s->current_action,
                                s->is_running,
                                s->manual_override,
                                s->safety_stop,
                                faults,
                                robot_start_blockers(s, imu, now),
                                s->control_epoch,
                                s->motion_sequence,
                                s->profile_sequence,
                                s->scan_request_sequence};
        (void)robot_diagnostics_log(DIAG_TELEMETRY_OWNER, DIAG_NAVIGATION,
                                    faults ? DIAG_WARNING : DIAG_INFO, now, navigation,
                                    COUNT(navigation));
    }
    if (due || s->profile_sequence != last_profile_sequence)
    {
        last_profile_sequence = s->profile_sequence;
        int64_t profile[] = {s->scan_status,
                             s->scan_valid_rays,
                             s->closest_distance_cm,
                             s->closest_angle_deg,
                             s->apparent_width_cm,
                             s->left_clearance_cm,
                             s->right_clearance_cm,
                             s->profile_valid,
                             s->width_valid,
                             s->apparent_width_available,
                             age(now, s->profile_timestamp_ms),
                             s->profile_sequence};
        (void)robot_diagnostics_log(DIAG_TELEMETRY_OWNER, DIAG_SONAR_PROFILE, DIAG_INFO, now,
                                    profile, COUNT(profile));
        /* Re-send completed evidence on the bounded periodic diagnostic tick
         * so losing one QoS0 record cannot permanently hide the edge probes. */
        if (s->profile_ready && s->edge_probe_mask && age(now, s->profile_timestamp_ms) <= 15000U)
        {
            int64_t probes[2 + OBSTACLE_EDGE_PROBE_COUNT] = {s->profile_sequence, s->edge_probe_mask};
            for (unsigned i = 0; i < OBSTACLE_EDGE_PROBE_COUNT; ++i)
                probes[2+i] = get(s->edge_probe_distances, 9U*i, 9);
            (void)robot_diagnostics_log(DIAG_TELEMETRY_OWNER, DIAG_EDGE_PROBES, DIAG_INFO, now,
                                        probes, COUNT(probes));
        }
    }
}
