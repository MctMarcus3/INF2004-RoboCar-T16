/* Bounded retry policy; all radio/lwIP calls remain in the owner task. */
#ifndef UTK_WIFI_RETRY_H
#define UTK_WIFI_RETRY_H
#include <stdbool.h>
#include <stdint.h>

enum { WIFI_RETRY_SCAN, WIFI_RETRY_JOIN, WIFI_RETRY_ADDRESS,
       WIFI_RETRY_ONLINE, WIFI_RETRY_BACKOFF };
enum { WIFI_JOIN_WAIT_MS = 30000, WIFI_ADDRESS_WAIT_MS = 30000,
       WIFI_RETRY_WAIT_MS = 5000 };
typedef struct {
    uint32_t since_ms; /* modulo clock; timed phases are shorter than one wrap */
    unsigned int phase : 3;
} WifiRetry;

static inline void wifi_retry_wait(WifiRetry *retry, uint32_t now) {
    retry->phase = WIFI_RETRY_BACKOFF;
    retry->since_ms = now;
}
static inline void wifi_retry_started(WifiRetry *retry, uint32_t now) {
    retry->phase = WIFI_RETRY_JOIN;
    retry->since_ms = now;
}
/* true requests one new join. A recovered link cancels a pending retry. */
static inline bool wifi_retry_poll(WifiRetry *retry, uint32_t now,
                                   bool link_up, bool address_ready, bool failed) {
    uint32_t elapsed = now - retry->since_ms;
    switch (retry->phase) {
    case WIFI_RETRY_SCAN:
        break;
    case WIFI_RETRY_JOIN:
        if (failed) wifi_retry_wait(retry, now);
        else if (link_up) {
            retry->phase = address_ready ? WIFI_RETRY_ONLINE : WIFI_RETRY_ADDRESS;
            retry->since_ms = now;
        } else if (elapsed >= WIFI_JOIN_WAIT_MS) wifi_retry_wait(retry, now);
        break;
    case WIFI_RETRY_ADDRESS:
        if (failed || !link_up) wifi_retry_wait(retry, now);
        else if (address_ready) retry->phase = WIFI_RETRY_ONLINE;
        else if (elapsed >= WIFI_ADDRESS_WAIT_MS) wifi_retry_wait(retry, now);
        break;
    case WIFI_RETRY_ONLINE:
        if (failed || !link_up) wifi_retry_wait(retry, now);
        else if (!address_ready) {
            retry->phase = WIFI_RETRY_ADDRESS;
            retry->since_ms = now;
        }
        break;
    case WIFI_RETRY_BACKOFF:
        if (!failed && link_up && address_ready) retry->phase = WIFI_RETRY_ONLINE;
        else if (elapsed >= WIFI_RETRY_WAIT_MS) {
            wifi_retry_started(retry, now);
            return true;
        }
        break;
    default:
        wifi_retry_wait(retry, now);
        break;
    }
    return false;
}
#endif
