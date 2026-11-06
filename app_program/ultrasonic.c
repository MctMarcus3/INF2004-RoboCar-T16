#include "ultrasonic.h"
#include <stdatomic.h>
#define SIO_INPUT UINT32_C(0xd0000004)
static atomic_uchar phase, authorized;
static atomic_uint rise_us, pulse_us, ping_started_us;
/* Full-width tokens prevent ABA while a bounded ISR is in flight. Task-side
 * authorization writers are serialized by RobotState; acquisition/cancel has
 * one perception owner. The shared GPIO IRQ has one non-reentrant core owner.
 * Only plain atomic loads/stores are needed on ARMv6-M. */
static atomic_uint authorization_generation, request_authorization, request_generation;
static atomic_uint rise_generation, result_generation;
static uint32_t previous_ping_us;
static atomic_uint observation_sequence, observation_pulse, observation_elapsed, observation_time;
static atomic_uchar observation_status;
static void observe(unsigned status, uint32_t pulse, uint32_t now)
{
    uint32_t seq = atomic_load(&observation_sequence);
    atomic_store(&observation_sequence,seq+1U);
    atomic_store(&observation_pulse,pulse);
    atomic_store(&observation_elapsed,now-atomic_load(&ping_started_us));
    atomic_store(&observation_time,now);
    atomic_store(&observation_status,(unsigned char)status);
    atomic_store(&observation_sequence,seq+2U);
}
bool ultrasonic_last_observation(UltrasonicObservation *out)
{
    if (!out) return false;
    for (unsigned attempt=0; attempt<3U; ++attempt)
    {
        uint32_t before=atomic_load(&observation_sequence);
        if (!before || (before & 1U)) continue;
        UltrasonicObservation value={0};
        value.pulse_us=atomic_load(&observation_pulse);
        value.elapsed_us=atomic_load(&observation_elapsed);
        value.timestamp_us=atomic_load(&observation_time);
        value.status=atomic_load(&observation_status);
        if (before==atomic_load(&observation_sequence)) { *out=value; return true; }
    }
    return false;
}
static uint32_t next_generation(atomic_uint *generation)
{
    uint32_t next = atomic_load(generation) + 1U;
    if (!next)
    {
        next = 1U;
    }
    atomic_store(generation, next);
    return next;
}
void ultrasonic_set_enabled(bool enabled)
{
    atomic_store(&authorized, 0);
    (void)next_generation(&authorization_generation);
    atomic_store(&phase, 0);
    atomic_store(&authorized, (unsigned char)enabled);
}
uint32_t ultrasonic_authorization_generation(void)
{
    return atomic_load(&authorization_generation);
}
void ultrasonic_cancel(void)
{
    (void)next_generation(&request_generation);
    atomic_store(&phase, 0);
}
void ultrasonic_init(void)
{
    atomic_store(&observation_sequence,0);
    out_w(UINT32_C(0x40014000) + 8U * ULTRASONIC_TRIG_PIN + 4U, 5U);
    out_w(UINT32_C(0x4001c000) + 4U + 4U * ULTRASONIC_TRIG_PIN, 0U);
    out_w(UINT32_C(0xd0000024), 1U << ULTRASONIC_TRIG_PIN);
    out_w(UINT32_C(0xd0000018), 1U << ULTRASONIC_TRIG_PIN);
    out_w(UINT32_C(0x40014000) + 8U * ULTRASONIC_ECHO_PIN + 4U, 5U);
    out_w(UINT32_C(0x4001c000) + 4U + 4U * ULTRASONIC_ECHO_PIN, 0x42U);
    out_w(UINT32_C(0xd0000028), 1U << ULTRASONIC_ECHO_PIN);
    atomic_store(&phase, 0);
}
void ultrasonic_echo_edge(uint32_t now, bool high)
{
    uint32_t generation = atomic_load(&request_generation);
    uint32_t authorization = atomic_load(&request_authorization);
    unsigned state = atomic_load(&phase);
    if (!generation || !atomic_load(&authorized) ||
        authorization != atomic_load(&authorization_generation) ||
        (uint32_t)(now - atomic_load(&ping_started_us)) > ULTRASONIC_ECHO_DEADLINE_US ||
        (high && state == 1U && (uint32_t)(now - atomic_load(&ping_started_us)) > 30000U))
    {
        return;
    }
    if (high && state == 1U)
    {
#ifdef ULTRASONIC_HOST_TEST
        extern void ultrasonic_test_edge_checkpoint(unsigned point);
        ultrasonic_test_edge_checkpoint(1U);
#endif
        atomic_store(&rise_us, now);
        atomic_store(&rise_generation, generation);
        atomic_store(&phase, 2);
    }
    else if (!high && state == 2U && atomic_load(&rise_generation) == generation)
    {
#ifdef ULTRASONIC_HOST_TEST
        extern void ultrasonic_test_edge_checkpoint(unsigned point);
        ultrasonic_test_edge_checkpoint(2U);
#endif
        atomic_store(&pulse_us, now - atomic_load(&rise_us));
        atomic_store(&result_generation, generation);
        atomic_store(&phase, 3);
    }
}
bool ultrasonic_begin(uint32_t now)
{
    unsigned state = atomic_load(&phase);
    uint32_t generation = atomic_load(&request_generation);
    /* An old ISR can finish after cancel/revoke. Its tagged state must never
     * block the next authorized acquisition or become a valid new result. */
    if (state && (atomic_load(&request_authorization) != atomic_load(&authorization_generation) ||
                  (state == 2U && atomic_load(&rise_generation) != generation) ||
                  (state == 3U && atomic_load(&result_generation) != generation)))
    {
        atomic_store(&phase, 0);
        state = 0;
    }
    if (!atomic_load(&authorized) || state ||
        (previous_ping_us && (uint32_t)(now - previous_ping_us) < 60000U))
    {
        return false;
    }
    /* A stuck-high ECHO is invalid, never interpreted as a clear path. */
    if (in_w(SIO_INPUT) & (1U << ULTRASONIC_ECHO_PIN))
    {
        return false;
    }
    previous_ping_us = now;
    (void)next_generation(&request_generation);
    atomic_store(&request_authorization, atomic_load(&authorization_generation));
    atomic_store(&ping_started_us, now);
    atomic_store(&phase, 1);
    out_w(UINT32_C(0xd0000014), 1U << ULTRASONIC_TRIG_PIN);
    uint32_t start = in_w(UINT32_C(0x40054028));
    while ((uint32_t)(in_w(UINT32_C(0x40054028)) - start) < 12U)
    {
    }
    out_w(UINT32_C(0xd0000018), 1U << ULTRASONIC_TRIG_PIN);
    return true;
}
bool ultrasonic_poll(uint32_t now, INT *cm)
{
    uint32_t generation = atomic_load(&request_generation);
    uint32_t authorization = atomic_load(&request_authorization);
    unsigned state = atomic_load(&phase);
    if (!state || !cm)
    {
        return false;
    }
    if (!atomic_load(&authorized) || authorization != atomic_load(&authorization_generation) ||
        (state == 2U && atomic_load(&rise_generation) != generation) ||
        (state == 3U && atomic_load(&result_generation) != generation))
    {
        atomic_store(&phase, 0);
        *cm = -1;
        observe(ECHO_CANCELED,0,now);
        return true;
    }
    if (state == 3U)
    {
        uint32_t width = atomic_load(&pulse_us);
        atomic_store(&phase, 0);
        unsigned distance = (width + 29U) / 58U;
        bool current = atomic_load(&authorized) &&
                       authorization == atomic_load(&authorization_generation) &&
                       generation == atomic_load(&request_generation);
        /* A completed pulse beyond the supported 400 cm range is explicit
         * out-of-range evidence. Do not assume every module ends at 38 ms. */
        unsigned result = !current ? ECHO_CANCELED : width < 58U ? ECHO_BAD_PULSE
                          : distance <= 400U ? ECHO_MEASURED : ECHO_OUT_OF_RANGE;
        *cm = result == ECHO_MEASURED ? (INT)distance
              : result == ECHO_OUT_OF_RANGE ? ULTRASONIC_NO_RETURN : -1;
        observe(result,width,now);
        return true;
    }
    if ((uint32_t)(now - atomic_load(&ping_started_us)) >= (state == 1U ? 30000U : ULTRASONIC_ECHO_DEADLINE_US))
    {
        atomic_store(&phase, 0);
        *cm = state == 1U ? ULTRASONIC_NO_RETURN : -1;
        observe(state == 1U ? ECHO_NO_RISE : ECHO_NO_FALL,0,now);
        return true;
    }
    return false;
}
INT ultrasonic_read_cm(void)
{
    /* Compatibility API for the preserved isolated test. Integrated perception
     * uses begin/poll and yields while waiting for echo edges. */
    uint32_t now = in_w(UINT32_C(0x40054028));
    if (!ultrasonic_begin(now))
    {
        return -1;
    }
    INT cm;
    while (!ultrasonic_poll(in_w(UINT32_C(0x40054028)), &cm))
    {
        (void)tk_dly_tsk(1);
    }
    return cm > 0 ? cm : -1; /* Preserve the old synchronous API. */
}
