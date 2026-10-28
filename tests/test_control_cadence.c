/* Relative-delay quantization model of kernel/tkernel/timer.c. This checks the
 * configured tick against sensor/control budgets, not physical MCU scheduling. */
#include "config.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
typedef struct
{
    unsigned missed, maximum_late_us;
} Result;
static uint64_t wake_time(uint64_t now, unsigned delay_ms, unsigned tick_ms)
{
    uint64_t tick_us = (uint64_t)tick_ms * 1000U;
    /* Kernel queues relative waits at current tick time + delay + TIMER_PERIOD,
     * then expires them on the first following timer interrupt. */
    uint64_t event_ms = (now / tick_us) * tick_ms + delay_ms + tick_ms;
    return ((event_ms + tick_ms - 1U) / tick_ms) * tick_us;
}
static Result run(unsigned tick_ms, unsigned period_us, unsigned phase_us)
{
    uint64_t next = phase_us, now = phase_us;
    Result result = {0};
    for (unsigned sample = 0; sample < 1000U; ++sample)
    {
        if (next > now)
        {
            now = wake_time(now, (unsigned)((next - now + 999U) / 1000U), tick_ms);
        }
        unsigned late = now > next ? (unsigned)(now - next) : 0U;
        if (late > result.maximum_late_us)
        {
            result.maximum_late_us = late;
        }
        now += 3500U; /* conservative isolated work budget, above logged3329us */
        next += period_us;
        if (now > next)
        {
            unsigned skipped = (unsigned)((now - next) / period_us + 1U);
            result.missed += skipped;
            next += (uint64_t)skipped * period_us;
        }
    }
    return result;
}
int main(void)
{
    for (unsigned phase = 0; phase < 1000U; phase += 71U)
    {
        Result imu = run(CNF_TIMER_PERIOD, 10000U, phase);
        Result motion = run(CNF_TIMER_PERIOD, 20000U, phase);
        assert(imu.missed == 0 && motion.missed == 0);
        assert(imu.maximum_late_us <= 2000U && motion.maximum_late_us <= 2000U);
    }
    Result old = run(10U, 10000U, 300U);
    assert(old.missed > 100U); /* the former tick cannot support this budget */
    puts("Timing: configured tick sustains modeled10ms/20ms releases across15 phases with3.5ms "
         "work; former10ms tick loses releases. Relative-delay model only, hardware timing "
         "unverified.");
}
