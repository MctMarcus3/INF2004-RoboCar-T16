#include "buddy4_codec.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
int main(void)
{
    int pitch;
    unsigned hump;
    uint8_t out[8];
    buddy4_snapshot_t s = {0};
    for (pitch = -9000; pitch <= 9000; pitch++) {
        for (hump = 0; hump < 3; hump++) {
            int16_t recovered;
            uint8_t recovered_hump;
            assert(buddy4_unpack_pitch_hump(buddy4_pack_pitch_hump((int16_t)pitch,
                (uint8_t)hump, true), &recovered, &recovered_hump));
            assert(abs(recovered - pitch) <= 150 && recovered_hump == hump);
        }
    }
    for (hump = 0; hump < 256; hump++) {
        int16_t decoded; uint8_t state;
        bool result = buddy4_unpack_pitch_hump((uint8_t)hump, &decoded, &state);
        assert(result == ((hump >> 2U) <= 60U && (hump & 3U) <= 2U));
    }
    assert(buddy4_pack_pitch_hump(-9001, 0, true) >> 2U == 61U);
    assert(buddy4_pack_pitch_hump(9001, 0, true) >> 2U == 62U);
    assert(buddy4_pack_pitch_hump(0, 0, false) == 255U);
    assert(buddy4_pack_pitch_hump(0, 3, true) == 255U);
    s.sequence = 0x1234; s.timestamp_us = 1000; s.pitch_cd = 0;
    s.flags = IMU_VALID | IMU_CALIBRATED | IMU_HEIGHT_EXPERIMENTAL;
    assert(!buddy4_encode(&s, 0x40, 1000, out, sizeof(out)));
    assert(buddy4_encode(&s, 0x10, 1000, out, sizeof(out)));
    assert(out[0] == 1 && out[1] == 120 && out[2] == 131 && out[3] == 16);
    assert(out[4] == 0x12 && out[5] == 0x34 && out[6] == 0 && out[7] == 0);
    s.hump_active = 1;
    assert(buddy4_encode(&s, 0x10, 1000, out, sizeof(out)));
    assert(out[0] == 1 && out[1] == 120 && out[2] == 131 && out[3] == 16);
    assert(out[4] == 0x12 && out[5] == 0x34 && out[6] == 0 && out[7] == 0);
    buddy4_snapshot_t stale = s;
    buddy4_apply_freshness(&stale, 101001);
    assert(!stale.hump_active && !(stale.flags & IMU_VALID));
    assert(!buddy4_encode(&s, 0, 1000, out, 7));
    assert(!buddy4_encode(NULL, 0, 1000, out, 8));
    assert(buddy4_encode(&s, 0, 101001, out, 8));
    assert(out[1] == 255 && (out[2] & IMU_STALE) && (out[3] & FAULT_IMU_FAIL));
    /* Bounded cross-core publication skew is not a stale/failure event. */
    assert(buddy4_encode(&s, 0, 999, out, 8) && out[1] == 120 && !out[6] && !out[7]);
    s.timestamp_us = 21000;
    assert(buddy4_encode(&s, 0, 1000, out, 8) && out[1] == 120 && !out[7]);
    s.timestamp_us = 21001;
    assert(buddy4_encode(&s, 0, 1000, out, 8) && out[1] == 255 && out[6] == 255 && out[7] == 255);
    s.sequence = 0;
    assert(buddy4_encode(&s, 0, 1000, out, 8) && out[6] == 255 && out[7] == 255);
    puts("Buddy4 codec: exhaustive pitch bounds, all byte codes, freshness and wire vectors passed.");
    return 0;
}
