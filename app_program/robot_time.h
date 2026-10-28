#ifndef ROBOT_TIME_H
#define ROBOT_TIME_H
#include <stdint.h>
#include <limits.h>
/* A caller can capture now just before another core publishes a sample. Treat
 * at most 20 ms of that bounded snapshot ordering skew as age zero. Do not turn
 * an arbitrary future/ancient timestamp into fresh data at the 32-bit wrap. */
static inline uint32_t robot_sample_age_ms(uint32_t now, uint32_t stamp)
{
    uint32_t elapsed = now - stamp;
    if (elapsed <= INT32_MAX) return elapsed;
    return (uint32_t)(stamp - now) <= 20U ? 0U : UINT32_MAX;
}
static inline uint64_t robot_sample_age_us(uint64_t now, uint64_t stamp)
{
    if (now >= stamp) return now - stamp;
    return stamp - now <= 20000U ? 0U : UINT64_MAX;
}
#endif
