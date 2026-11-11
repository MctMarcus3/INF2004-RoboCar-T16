/* The real perception task serving navigation-directed sonar probes (adaptive
 * bypass) on a fake clock: servo settling before the first ping, one batch per
 * request, no mixing of pings between requests, nothing published while the
 * car is moving or the mission has stopped, the head recentred afterwards, and
 * the forward "nothing in range" / single-miss rules used on bypass legs.
 * Hardware calls are stubs; no robot is accessed. */
#include "task_perception.h"
#include "robot_state.h"
#include "navigation_logic.h"
#include "avoid_logic.h"
#include "servo.h"
#include "ultrasonic.h"
#include "robot_diagnostics.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

const uint16_t servo_stopped_settle_ms = 0;
static uint64_t clock_us = 1000000;
static jmp_buf finished;
static int head = 90;
static uint32_t head_written_ms, last_ping_ms, first_ping_after_move_ms;
static unsigned pings, step, delays;
static int script[16];
static unsigned script_at, script_len;
static bool pending;

static uint32_t ms(void)
{
    return (uint32_t)(clock_us / 1000U);
}
static void play(const int *values, unsigned count)
{
    memcpy(script, values, count * sizeof(int));
    script_len = count;
    script_at = 0;
}
uint64_t buddy4_time_us(void)
{
    return clock_us;
}
void servo_init(void)
{
}
void servo_set_angle(INT value)
{
    int target = value - ROBOT_SERVO_OFFSET_DEG;
    if (target != head)
    {
        head = target;
        head_written_ms = ms();
        first_ping_after_move_ms = 0;
    }
}
unsigned servo_read_pwm_status(INT value, unsigned *pulse)
{
    *pulse = 1000U + (unsigned)value * 1000U / 180U;
    return 1;
}
void ultrasonic_init(void)
{
}
uint32_t ultrasonic_authorization_generation(void)
{
    return 1;
}
void ultrasonic_cancel(void)
{
    pending = false;
}
bool robot_ultrasonic_begin(uint32_t now)
{
    (void)now;
    assert(!pending);
    if (pings) assert(ms() - last_ping_ms >= 60U); /* HC-SR04 cycle time */
    pending = true;
    last_ping_ms = ms();
    if (!first_ping_after_move_ms) first_ping_after_move_ms = ms();
    ++pings;
    return true;
}
bool ultrasonic_begin(uint32_t now)
{
    return robot_ultrasonic_begin(now);
}
bool ultrasonic_poll(uint32_t now, INT *cm)
{
    (void)now;
    assert(pending);
    pending = false;
    *cm = script_len ? script[script_at < script_len ? script_at : script_len - 1U] : 80;
    ++script_at;
    return true;
}
void robot_diagnostics_sonar_raw(uint32_t now, unsigned angle, unsigned phase, int cm, unsigned attempt)
{
    (void)now;
    (void)cm;
    assert(angle <= 180U && phase <= 3U && attempt >= 1U && attempt <= 5U); /* fits the wire schema */
}
void robot_diagnostics_sonar_ray(uint32_t now, unsigned angle, unsigned phase, unsigned cm, unsigned count,
                                 unsigned attempts)
{
    (void)now;
    (void)angle;
    (void)phase;
    (void)cm;
    (void)count;
    (void)attempts;
}
bool robot_shared_update_fault(uint8_t owned, bool active)
{
    (void)owned;
    (void)active;
    return true;
}
static void request(RobotState *s, unsigned deg, bool early, const int *values, unsigned count)
{
    s->probe_hold = 1;
    s->probe_head_deg = deg;
    s->probe_early = early;
    ++s->probe_request_seq;
    play(values, count);
    pings = 0;
}
static bool served(const RobotState *s)
{
    return s->probe_result_seq == s->probe_request_seq;
}
/* Plays the navigation task: called from every task delay. */
ER tk_dly_tsk(RELTIM delay)
{
    static uint32_t mark;
    static unsigned settled_pings;
    RobotState *s = robot_state_get();
    clock_us += (uint64_t)delay * 1000U;
    assert(++delays < 200000U);
    switch (step)
    {
    case 0: /* running mission, stopped at the obstacle: full batch at commanded 30 */
    {
        const int v[] = {50, 51, 50, 49, 50};
        s->is_running = 1;
        s->ultrasonic_enabled = s->motor_stopped = s->application_ready = 1;
        s->nav_state = NAV_SCAN;
        s->avoid_guard = AVG_HOLD;
        request(s, 30, false, v, 5);
        mark = ms();
        ++step;
        break;
    }
    case 1:
        assert(!s->range_valid && !s->range_open); /* never a forward range while the head is held */
        if (!served(s)) break;
        assert(head == 30 && s->scan_angle_deg == 30U);
        /* 90 -> 30 is 60 commanded degrees: 180 + 4 x 60 ms before the first ping. */
        assert(first_ping_after_move_ms - head_written_ms >= AVOID_SETTLE_BASE_MS + AVOID_SETTLE_PER_DEG_MS * 60U);
        assert(pings == 5U && s->probe_count == 5U);
        assert(s->probe_cm[0] == 50U && s->probe_cm[1] == 51U && s->probe_cm[3] == 49U && s->probe_cm[4] == 50U);
        assert(ms() - mark >= 420U + 4U * 60U); /* settle plus four ping intervals */
        {
            const int v[] = {30, 31, 30, 90, 90};
            request(s, 60, true, v, 5); /* scan batch: may end after three agreeing echoes */
        }
        ++step;
        break;
    case 2:
        if (!served(s)) break;
        assert(head == 60 && pings == 3U && s->probe_count == 3U);
        assert(s->probe_cm[0] == 30U && s->probe_cm[1] == 31U && s->probe_cm[2] == 30U && s->probe_cm[3] == 0U);
        assert(first_ping_after_move_ms - head_written_ms >= AVOID_SETTLE_BASE_MS + AVOID_SETTLE_PER_DEG_MS * 30U);
        {
            const int v[] = {30, ULTRASONIC_NO_RETURN, 30, -1, 500};
            request(s, 90, true, v, 5); /* a missing echo: no early end; fault and over-range are typed */
        }
        ++step;
        break;
    case 3:
        if (!served(s)) break;
        assert(pings == 5U && s->probe_count == 5U);
        assert(s->probe_cm[1] == SCAN_RAW_NO_RETURN && s->probe_cm[3] == SCAN_RAW_FAULT && s->probe_cm[4] == 400U);
        {
            const int v[] = {20, 20, 20, 20, 20};
            s->motor_stopped = 0; /* still rolling: no batch may be taken */
            request(s, 90, false, v, 5);
        }
        mark = ms();
        ++step;
        break;
    case 4:
        assert(!served(s));
        if (ms() - mark < 400U) break;
        assert(pings == 0U);
        s->motor_stopped = 1;
        ++step;
        break;
    case 5: /* a new request arrives mid-batch: the half batch is discarded */
        if (pings < 2U) break;
        {
            const int v[] = {70, 70, 70, 70, 70};
            assert(!served(s));
            request(s, 90, false, v, 5);
        }
        ++step;
        break;
    case 6:
        if (!served(s)) break;
        assert(s->probe_count == 5U);
        for (unsigned i = 0; i < 5U; ++i) assert(s->probe_cm[i] == 70U); /* nothing from the 20 cm batch */
        {
            const int v[] = {33, 33, 33, 33, 33};
            request(s, 150, false, v, 5);
        }
        ++step;
        break;
    case 7:
        if (!served(s)) break;
        /* Release: the head recentres and the forward range needs fresh echoes. */
        s->probe_hold = 0;
        {
            const int v[] = {44};
            play(v, 1);
        }
        pings = 0;
        mark = ms();
        ++step;
        break;
    case 8:
        if (!s->range_valid)
        {
            assert(ms() - mark < 2000U);
            break;
        }
        assert(head == 90 && s->front_distance_cm == 44U && pings >= 3U);
        /* 150 -> 90: the first forward ping waited for the head to settle. */
        assert(first_ping_after_move_ms - head_written_ms >= AVOID_SETTLE_BASE_MS + AVOID_SETTLE_PER_DEG_MS * 60U);
        /* Mission rule outside a bypass leg: one missing echo invalidates. */
        s->avoid_guard = AVG_NONE;
        s->nav_state = NAV_FOLLOW;
        {
            const int v[] = {ULTRASONIC_NO_RETURN, 44, 44, 44, 44};
            play(v, 5);
        }
        settled_pings = pings;
        ++step;
        break;
    case 9:
        if (pings == settled_pings) break;
        if (pings == settled_pings + 1U && script_at >= 1U && !pending)
        {
            assert(!s->range_valid && !s->range_open);
            ++step;
        }
        break;
    case 10:
        if (!s->range_valid) break;
        /* On a bypass leg: one missing echo keeps the range, the second drops
         * it, the third reports "nothing in range" (not a distance). */
        s->nav_state = NAV_BYPASS;
        s->avoid_guard = AVG_LEG;
        {
            const int v[] = {ULTRASONIC_NO_RETURN, ULTRASONIC_NO_RETURN, ULTRASONIC_NO_RETURN, ULTRASONIC_NO_RETURN, 61};
            play(v, 5);
        }
        mark = 0;
        ++step;
        break;
    case 11:
        if (pending) break;
        if (script_at == 1U) assert(s->range_valid && !s->range_open && s->front_distance_cm == 44U);
        if (script_at == 2U)
        {
            assert(!s->range_valid && !s->range_open);
            mark = 1;
        }
        if (script_at == 3U)
        {
            assert(mark == 1U && !s->range_valid && s->range_open && s->front_distance_cm == 0U);
            ++step;
        }
        break;
    case 12:
        if (pending || script_at < 5U) break;
        assert(!s->range_open); /* an echo ends "nothing in range" at once */
        /* A malformed pulse never counts toward "nothing in range". */
        {
            const int v[] = {ULTRASONIC_NO_RETURN, ULTRASONIC_NO_RETURN, -1, ULTRASONIC_NO_RETURN, ULTRASONIC_NO_RETURN};
            play(v, 5);
        }
        ++step;
        break;
    case 13:
        if (pending || script_at < 5U) break;
        assert(!s->range_open && !s->range_valid);
        /* Mission stopped (GP21) with a request still set: the task lets go. */
        s->probe_hold = 1;
        s->probe_head_deg = 30;
        ++s->probe_request_seq;
        s->is_running = 0;
        s->safety_stop = 1;
        mark = ms();
        ++step;
        break;
    case 14:
        if (ms() - mark < 600U) break;
        assert(head == 90 && !served(s));
        longjmp(finished, 1);
    default:
        assert(false);
    }
    return E_OK;
}
int main(void)
{
    assert(robot_state_init());
    RobotState *s = robot_state_get();
    memset(s, 0, sizeof(*s));
    if (!setjmp(finished)) perception_task(0, NULL);
    assert(step == 14U);
    puts("Probe perception: settle before the first ping, one batch per request, early end only on three "
         "agreeing echoes, no batch while rolling or after STOP, recentre and fresh forward range, "
         "single-miss and nothing-in-range rules on bypass legs passed.");
    return 0;
}
