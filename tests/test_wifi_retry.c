#include "../lib/libwifi/sysdepend/pico_rp2040/wifi_retry.h"
#include <assert.h>
#include <stdio.h>

int main(void) {
    WifiRetry r = {0};
    assert(!wifi_retry_poll(&r, 60000, false, false, false)); /* scan owns startup */
    wifi_retry_started(&r, 100);
    assert(!wifi_retry_poll(&r, 30099, false, false, false));
    assert(!wifi_retry_poll(&r, 30100, false, false, false)); /* join timed out */
    assert(r.phase == WIFI_RETRY_BACKOFF);
    assert(!wifi_retry_poll(&r, 35099, false, false, false));
    assert(wifi_retry_poll(&r, 35100, false, false, false));
    assert(!wifi_retry_poll(&r, 35101, false, false, false)); /* exactly one retry */
    assert(!wifi_retry_poll(&r, 35200, true, false, false));
    assert(r.phase == WIFI_RETRY_ADDRESS);
    assert(!wifi_retry_poll(&r, 65199, true, false, false));
    assert(!wifi_retry_poll(&r, 65200, true, false, false)); /* DHCP timed out */
    assert(r.phase == WIFI_RETRY_BACKOFF);
    assert(!wifi_retry_poll(&r, 67000, true, true, false)); /* late lease recovers */
    assert(r.phase == WIFI_RETRY_ONLINE);
    assert(!wifi_retry_poll(&r, 70000, true, true, false)); /* stable link untouched */
    assert(!wifi_retry_poll(&r, 71000, false, false, false));
    assert(wifi_retry_poll(&r, 76000, false, false, false)); /* runtime drop */
    assert(!wifi_retry_poll(&r, 76001, false, false, true)); /* bad auth/no SSID */
    assert(wifi_retry_poll(&r, 81001, false, false, true));
    wifi_retry_wait(&r, 90000); /* immediate driver rejection */
    assert(!wifi_retry_poll(&r, 94999, false, false, false));
    assert(wifi_retry_poll(&r, 95000, false, false, false));
    assert(!wifi_retry_poll(&r, 95100, true, true, false));
    assert(!wifi_retry_poll(&r, 95200, true, false, false)); /* lost lease */
    assert(r.phase == WIFI_RETRY_ADDRESS);
    assert(!wifi_retry_poll(&r, 125200, true, false, false));
    assert(wifi_retry_poll(&r, 130200, true, false, false));
    wifi_retry_started(&r, UINT32_MAX - 9999U);
    assert(!wifi_retry_poll(&r, 20000U, false, false, false)); /* clock wrap */
    assert(wifi_retry_poll(&r, 25000U, false, false, false));
    puts("Wi-Fi retries: startup failure, DHCP timeout/late lease, link/lease loss, backoff and clock wrap passed.");
}
