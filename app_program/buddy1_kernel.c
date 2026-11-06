#if BUDDY1
#include "buddy4_kernel.h"
#include <tm/tmonitor.h>
#include <stdatomic.h>
#include <string.h>
#include "buddy1.h"
#include "config_store.h"
#include "robot_navigation.h"
#include "ultrasonic.h"
#include "buddy4_runtime.h"
#include "robot_scan.h"
#include "servo.h"

#define RX_SIZE 2048U
static uint8_t rx[RX_SIZE];
/* Atomic containers respect hardware access granularity; only USB writes head
 * and dropped, only the telemetry task writes tail. Never use an RMW in ISR. */
static atomic_ushort rx_head, rx_tail, rx_dropped;
static atomic_uint profile_generation, session_id, status_generation;
static atomic_ushort period_ms = 200;
static ID bridge_mutex, command_buffer;
static RuntimeProfile profile;
static uint8_t snapshot[BUDDY1_SNAPSHOT_BYTES];
static Buddy1Link link_state;
static struct
{
    unsigned int configured : 1;
    unsigned int snapshot_valid : 1;
} flags;
static char line[ROBOT_PROFILE_LINE_MAX];
static struct
{
    unsigned int used : 11;
    unsigned int discard : 1;
} input;
static uint16_t seen_dropped;

static bool bridge_lock(TMO timeout)
{
    return bridge_mutex > 0 && tk_loc_mtx(bridge_mutex, timeout) == E_OK;
}
bool buddy1_init(void)
{
    if (bridge_mutex > 0)
    {
        return false;
    }
    T_CMTX m = {0};
    m.mtxatr = TA_INHERIT;
    bridge_mutex = tk_cre_mtx(&m);
    T_CMBF q = {0};
    q.bufsz = 128;
    q.maxmsz = BUDDY1_MAX_COMMAND_BYTES;
    command_buffer = tk_cre_mbf(&q);
    if (bridge_mutex <= 0 || command_buffer <= 0)
    {
        return false;
    }
    RuntimeProfile saved;
    size_t size = 0;
    if (config_store_load(&saved, sizeof(saved), &size) && size == sizeof(saved) &&
        runtime_profile_validate(&saved))
    {
        (void)buddy1_profile_load(&saved);
    }
    memset(&saved, 0, sizeof(saved));
    return true;
}
void buddy1_usb_byte(unsigned char byte)
{
    unsigned head = atomic_load(&rx_head), next = (head + 1U) % RX_SIZE;
    if (next == atomic_load(&rx_tail))
    {
        atomic_store(&rx_dropped, (uint16_t)(atomic_load(&rx_dropped) + 1U));
        return;
    }
    rx[head] = byte;
    atomic_store(&rx_head, (uint16_t)next);
}
uint32_t buddy1_profile_generation(void)
{
    return atomic_load(&profile_generation);
}
bool buddy1_profile_read(RuntimeProfile *out, uint32_t *generation)
{
    if (!out || !generation || !bridge_lock(TMO_POL))
    {
        return false;
    }
    bool valid = flags.configured;
    if (valid)
    {
        *out = profile;
        *generation = atomic_load(&profile_generation);
    }
    (void)tk_unl_mtx(bridge_mutex);
    return valid;
}
bool buddy1_profile_export(RuntimeProfile *out)
{
    uint32_t generation;
    return buddy1_profile_read(out, &generation);
}
bool buddy1_profile_load(const RuntimeProfile *p)
{
    if (!runtime_profile_validate(p) || !bridge_lock(TMO_FEVR))
    {
        return false;
    }
    profile = *p;
    flags.configured = 1;
    /* Sole writer is the task-side provisioning path; load/store avoids
     * requiring unsupported atomic RMW intrinsics on Cortex-M0+. */
    atomic_store(&profile_generation, atomic_load(&profile_generation) + 1U);
    (void)tk_unl_mtx(bridge_mutex);
    return true;
}
void buddy1_link_publish(const Buddy1Link *value)
{
    if (value && bridge_lock(TMO_POL))
    {
        link_state = *value;
        (void)tk_unl_mtx(bridge_mutex);
    }
}
bool buddy1_link_read(Buddy1Link *out)
{
    if (!out || !bridge_lock(TMO_POL))
    {
        return false;
    }
    *out = link_state;
    (void)tk_unl_mtx(bridge_mutex);
    return true;
}
void buddy1_snapshot_publish(const uint8_t payload[BUDDY1_SNAPSHOT_BYTES])
{
    if (payload && bridge_lock(TMO_FEVR))
    {
        memcpy(snapshot, payload, sizeof(snapshot));
        flags.snapshot_valid = 1;
        (void)tk_unl_mtx(bridge_mutex);
    }
}
bool buddy1_snapshot_read(uint8_t out[BUDDY1_SNAPSHOT_BYTES])
{
    if (!out || !bridge_lock(TMO_POL))
    {
        return false;
    }
    bool valid = flags.snapshot_valid;
    if (valid)
    {
        memcpy(out, snapshot, sizeof(snapshot));
    }
    (void)tk_unl_mtx(bridge_mutex);
    return valid;
}
bool buddy1_command_queue(const uint8_t *payload, size_t size)
{
    return payload && size > 0 && size <= BUDDY1_MAX_COMMAND_BYTES && command_buffer > 0 &&
           tk_snd_mbf(command_buffer, payload, (INT)size, TMO_POL) == E_OK;
}
int buddy1_command_receive(uint8_t out[BUDDY1_MAX_COMMAND_BYTES])
{
    return command_buffer > 0 ? tk_rcv_mbf(command_buffer, out, TMO_POL) : 0;
}
uint32_t buddy1_session_id(void)
{
    return atomic_load(&session_id);
}
void buddy1_set_session(uint32_t session)
{
    atomic_store(&session_id, session);
}
uint16_t buddy1_period_ms(void)
{
    return atomic_load(&period_ms);
}
void buddy1_set_period_ms(uint16_t period)
{
    if (period >= 100U && period <= 10000U)
    {
        atomic_store(&period_ms, period);
    }
}
void buddy1_request_status(void)
{
    atomic_store(&status_generation, atomic_load(&status_generation) + 1U);
}
uint32_t buddy1_status_generation(void)
{
    return atomic_load(&status_generation);
}

static void apply_console_line(void)
{
    RuntimeProfile candidate;
    if (!strncmp(line, "ROBOCFG1 ", 9))
    {
        bool ok =
            runtime_profile_decode(line, input.used, &candidate) && buddy1_profile_load(&candidate);
        memset(&candidate, 0, sizeof(candidate));
        tm_putstring((const UB *)(ok ? "ROBOCFG OK RAM\n" : "ROBOCFG ERROR\n"));
    }
    else if (!strcmp(line, "ROBOSAVE"))
    {
        bool ok =
            buddy1_profile_export(&candidate) && config_store_save(&candidate, sizeof(candidate));
        memset(&candidate, 0, sizeof(candidate));
        tm_putstring((const UB *)(ok ? "ROBOSAVE OK SAVED\n" : "ROBOSAVE ERROR\n"));
    }
    else if (!strcmp(line, "ROBOSONAR 1") || !strcmp(line, "ROBOSONAR 0"))
    {
        robot_hardware_confirm(line[10] == '1');
        tm_putstring((const UB *)"ROBOSONAR OK\n");
    }
    else if (!strcmp(line, "ROBOPAN 30") || !strcmp(line, "ROBOPAN 90") ||
             !strcmp(line, "ROBOPAN 150") || !strcmp(line, "ROBOPAN RELEASE"))
    {
        uint32_t now = (uint32_t)(buddy4_time_us() / 1000U);
        bool release = !strcmp(line, "ROBOPAN RELEASE");
        robot_state_lock();
        RobotState *s = robot_state_get();
        bool ok = release || robot_servo_hold_request_locked(s,
            !strcmp(line, "ROBOPAN 30") ? 30U : !strcmp(line, "ROBOPAN 90") ? 90U : 150U, now);
        if (release && s->servo_hold_active) s->servo_hold_deadline_ms = now;
        robot_state_unlock();
        tm_putstring((const UB *)(ok ? (release ? "ROBOPAN OK RELEASE\n" : "ROBOPAN OK HOLD\n")
                                     : "ROBOPAN ERROR\n"));
    }
    else if (!strncmp(line, "ROBOPAN", 7))
    {
        tm_putstring((const UB *)"ROBOPAN ERROR\n");
    }
    else if (!strcmp(line, "ROBOSERVO"))
    {
        const ServoPulseProfile *p = &servo_pulse_profile;
        tm_printf((UB *)"ROBOSERVO profile=%u origin_deg=%u origin_us=%u span_us=%u span_deg=%u min_us=%u max_us=%u settle_ms=%u\n",
                  (unsigned)p->profile_id, (unsigned)p->origin_angle_deg,
                  (unsigned)p->origin_pulse_us, (unsigned)p->span_us, (unsigned)p->span_deg,
                  (unsigned)p->minimum_us, (unsigned)p->maximum_us, (unsigned)servo_stopped_settle_ms);
    }
    else if (!strcmp(line, "ROBOECHO"))
    {
        UltrasonicObservation value;
        if (ultrasonic_last_observation(&value))
            tm_printf((UB *)"ROBOECHO status=%u pulse_us=%lu elapsed_us=%lu age_ms=%lu\n",
                      (unsigned)value.status,(unsigned long)value.pulse_us,
                      (unsigned long)value.elapsed_us,
                      (unsigned long)(((uint32_t)buddy4_time_us()-value.timestamp_us)/1000U));
        else tm_putstring((const UB *)"ROBOECHO UNAVAILABLE\n");
    }
    else if (input.used)
    {
        tm_putstring((const UB *)"ROBOCMD ERROR\n");
    }
}
/* Task context on physical core0. Flash save is never called inside an MQTT
 * callback; root storage verifies disarmed state and parks the other core. */
void buddy1_console_poll(void)
{
    uint16_t dropped = atomic_load(&rx_dropped);
    if (dropped != seen_dropped)
    {
        input.discard = 1;
        seen_dropped = dropped;
    }
    for (unsigned budget = 0; budget < 512U; ++budget)
    {
        unsigned tail = atomic_load(&rx_tail);
        if (tail == atomic_load(&rx_head))
        {
            break;
        }
        unsigned char byte = rx[tail];
        atomic_store(&rx_tail, (uint16_t)((tail + 1U) % RX_SIZE));
        if (byte == '\r')
        {
            continue;
        }
        if (byte == '\n')
        {
            line[input.used] = 0;
            if (!input.discard)
            {
                apply_console_line();
            }
            else
            {
                tm_putstring((const UB *)"ROBOCMD ERROR\n");
            }
            memset(line, 0, sizeof(line));
            input.used = 0;
            input.discard = 0;
        }
        else if (byte && input.used + 1U < sizeof(line) && !input.discard)
        {
            line[input.used++] = (char)byte;
        }
        else
        {
            input.discard = 1;
        }
    }
}
#endif
