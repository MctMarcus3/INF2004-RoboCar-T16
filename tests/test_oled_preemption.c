/* Exercise the real bit-banged display driver. MMIO/time are simulated; no LCD
 * or physical MCU deadline is measured by this scheduling regression. */
#include "sh1106.h"
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
static unsigned writes, releases, yields, disable_calls;
static bool dispatch_disabled;
ER tk_dis_dsp(void)
{
    ++disable_calls;
    dispatch_disabled = true;
    return E_OK;
}
ER tk_ena_dsp(void)
{
    dispatch_disabled = false;
    return E_OK;
}
void oled_test_out(uintptr_t address, UW value)
{
    assert(address == UINT32_C(0xd0000014) || address == UINT32_C(0xd0000018));
    assert(value == (1U << 14) || value == (1U << 15));
    ++writes;
    /* A representative higher-priority release arrives during an I2C byte.
     * Removing page yields must not make the transfer non-preemptible again. */
    if (writes % 256U == 0U && !dispatch_disabled)
    {
        ++releases;
    }
}
ER tk_dly_tsk(RELTIM ms)
{
    assert(ms == 1U && !dispatch_disabled);
    ++yields;
    return E_OK;
}
int main(void)
{
    sh1106_clear();
    sh1106_cursor(0, 0);
    sh1106_print("PREEMPTIBLE OLED");
    sh1106_update();
    assert(writes > 20000U && releases > 50U);
    assert(yields == SH1106_LCD_PAGES && disable_calls == 0U && !dispatch_disabled);
    puts("OLED: real frame transfer leaves dispatch enabled, permits simulated higher-priority "
         "releases during bytes, yields at all8 page boundaries; no hardware timing claim.");
}
