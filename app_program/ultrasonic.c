#include "ultrasonic.h"
#include <stdatomic.h>
#define SIO_INPUT UINT32_C(0xd0000004)
/* HC-SR04-style modules signal no return with an approximately 38 ms HIGH
 * pulse. The 35..42 ms acceptance band allows timing variation; it is not a
 * measured distance. Require a falling edge, and bound the entire acquisition
 * to 45 ms so a stuck-high signal remains a fault. */
#define ECHO_RISE_TIMEOUT_US 30000U
#define ECHO_RESPONSE_TIMEOUT_US 45000U
#define ECHO_NO_RETURN_MIN_US 35000U
#define ECHO_NO_RETURN_MAX_US 42000U
static atomic_uchar phase, authorized;
static atomic_uint rise_us, pulse_us, ping_started_us;
/* Full-width tokens prevent ABA while a bounded ISR is in flight. Task-side
 * authorization writers are serialized by RobotState; acquisition/cancel has
 * one perception owner. The shared GPIO IRQ has one non-reentrant core owner.
 * Only plain atomic loads/stores are needed on ARMv6-M. */
static atomic_uint authorization_generation, request_authorization, request_generation;
static atomic_uint rise_generation, result_generation;
static uint32_t previous_ping_us;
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
        (uint32_t)(now - atomic_load(&ping_started_us)) > ECHO_RESPONSE_TIMEOUT_US)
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
bool ultrasonic_poll_result(uint32_t now, INT *cm,
                            RangeStatus *status)
{
    if (!cm || !status)
    {
        return false;
    }

    /* Default: never leave an old distance looking valid. */
    *cm = -1;
    *status = RANGE_UNAVAILABLE;

    uint32_t generation = atomic_load(&request_generation);
    uint32_t authorization = atomic_load(&request_authorization);
    unsigned state = atomic_load(&phase);

    if (!state)
    {
        return false;
    }

    /* Reject canceled, unauthorized or obsolete acquisitions. */
    if (!atomic_load(&authorized) ||
        authorization != atomic_load(&authorization_generation) ||
        (state == 2U &&
         atomic_load(&rise_generation) != generation) ||
        (state == 3U &&
         atomic_load(&result_generation) != generation))
    {
        atomic_store(&phase, 0);
        return true; /* RANGE_UNAVAILABLE */
    }

    /* Both edges arrived: inspect the completed pulse. */
    if (state == 3U)
    {
        uint32_t width = atomic_load(&pulse_us);
        atomic_store(&phase, 0);

        unsigned distance = (width + 29U) / 58U;

        bool current =
            atomic_load(&authorized) &&
            authorization == atomic_load(&authorization_generation) &&
            generation == atomic_load(&request_generation);

        if (!current)
        {
            return true; /* RANGE_UNAVAILABLE */
        }

        if (width >= 58U && distance <= 400U)
        {
            *cm = (INT)distance;
            *status = RANGE_VALID;
        }
        else if (width >= ECHO_NO_RETURN_MIN_US && width <= ECHO_NO_RETURN_MAX_US)
        {
            *status = RANGE_NO_ECHO;
        }
        else
        {
            *status = RANGE_BAD_ECHO;
        }

        return true;
    }

    /* Acquisition timed out before receiving a complete pulse. */
    uint32_t timeout = state == 1U ? ECHO_RISE_TIMEOUT_US : ECHO_RESPONSE_TIMEOUT_US;
    if ((uint32_t)(now - atomic_load(&ping_started_us)) >= timeout)
    {
        atomic_store(&phase, 0);

        bool current =
            atomic_load(&authorized) &&
            authorization == atomic_load(&authorization_generation) &&
            generation == atomic_load(&request_generation);

        if (current)
        {
            *status = state == 1U
                ? RANGE_NO_ECHO
                : RANGE_BAD_ECHO;
        }

        return true;
    }

    return false; /* Still waiting; not a completed no-echo result. */
}

/* Preserve the existing interface for current callers. */
bool ultrasonic_poll(uint32_t now, INT *cm)
{
    RangeStatus status;
    return ultrasonic_poll_result(now, cm, &status);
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
    return cm;
}
