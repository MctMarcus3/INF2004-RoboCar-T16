#include "buddy4_codec.h"
#include "robot_time.h"
uint8_t buddy4_pack_pitch_hump(int16_t pitch, uint8_t hump, bool valid)
{
    unsigned code;
    if (!valid || hump > 2U) return UINT8_C(0xff);
    if (pitch < -9000) code = 61U;
    else if (pitch > 9000) code = 62U;
    else code = (unsigned)(((int32_t)pitch + 9000 + 150) / 300);
    return (uint8_t)((code << 2U) | hump);
}
bool buddy4_unpack_pitch_hump(uint8_t packed, int16_t *pitch, uint8_t *hump)
{
    unsigned code = packed >> 2U;
    if (pitch == NULL || hump == NULL) return false;
    *hump = packed & 3U;
    if (code > 60U || *hump > 2U) return false;
    *pitch = (int16_t)((int32_t)code * 300 - 9000);
    return true;
}
bool buddy4_encode(const buddy4_snapshot_t *input, uint8_t faults,
                   uint64_t now, uint8_t *out, size_t capacity)
{
    buddy4_snapshot_t s;
    uint16_t age = UINT16_MAX;
    if (input == NULL || out == NULL || capacity < BUDDY4_WIRE_SIZE ||
        (faults & (uint8_t)~FAULT_ALL) != 0U) return false;
    s = *input;
    buddy4_apply_freshness(&s, now);
    uint64_t elapsed = robot_sample_age_us(now, s.timestamp_us);
    if (s.sequence != 0U && elapsed != UINT64_MAX) {
        uint64_t ms = elapsed / 1000U;
        age = ms > 65534U ? 65534U : (uint16_t)ms;
    }
    if ((s.flags & IMU_VALID) == 0U) faults |= FAULT_IMU_FAIL;
    out[0] = BUDDY4_WIRE_VERSION;
    out[1] = buddy4_pack_pitch_hump(s.pitch_cd, s.state & 3U,
                                   (s.flags & IMU_VALID) != 0U);
    out[2] = s.flags;
    out[3] = faults;
    out[4] = (uint8_t)(s.sequence >> 8U);
    out[5] = (uint8_t)s.sequence;
    out[6] = (uint8_t)(age >> 8U);
    out[7] = (uint8_t)age;
    return true;
}
