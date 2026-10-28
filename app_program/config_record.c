#include "config_record.h"

#include <string.h>

static uint32_t read_u32(const uint8_t *data)
{
    return (uint32_t)data[0] | (uint32_t)data[1] << 8U | (uint32_t)data[2] << 16U |
           (uint32_t)data[3] << 24U;
}

static void write_u32(uint8_t *data, uint32_t value)
{
    for (unsigned index = 0; index < 4U; ++index)
    {
        data[index] = (uint8_t)(value >> (index * 8U));
    }
}

static uint32_t crc_update(uint32_t crc, const uint8_t *data, size_t length)
{
    for (size_t index = 0; index < length; ++index)
    {
        crc ^= data[index];
        for (unsigned bit = 0; bit < 8U; ++bit)
        {
            crc = (crc >> 1U) ^ ((crc & 1U) ? UINT32_C(0xedb88320) : 0U);
        }
    }
    return crc;
}

static uint32_t record_crc(const uint8_t *record, size_t length)
{
    uint32_t crc = crc_update(UINT32_MAX, record, 12U);
    return ~crc_update(crc, record + CONFIG_RECORD_HEADER_SIZE, length);
}

bool config_record_encode(uint8_t out[CONFIG_RECORD_PROGRAM_SIZE], const void *payload,
                          size_t length, uint32_t generation)
{
    if (out == NULL || payload == NULL || length == 0U || length > CONFIG_RECORD_PAYLOAD_MAX)
    {
        return false;
    }
    memset(out, 0xff, CONFIG_RECORD_PROGRAM_SIZE);
    memcpy(out, "RCF1", 4U);
    out[4] = 1U; /* storage format, independent of firmware wire protocol */
    out[5] = 0U;
    out[6] = (uint8_t)length;
    out[7] = (uint8_t)(length >> 8U); /* ten meaningful length bits */
    write_u32(out + 8U, generation);
    memcpy(out + CONFIG_RECORD_HEADER_SIZE, payload, length);
    write_u32(out + 12U, record_crc(out, length));
    return true;
}

bool config_record_read(const uint8_t *record, size_t capacity, uint32_t *generation,
                        size_t *length)
{
    if (record == NULL || generation == NULL || length == NULL ||
        capacity < CONFIG_RECORD_HEADER_SIZE || memcmp(record, "RCF1", 4U) != 0 ||
        record[4] != 1U || record[5] != 0U || (record[7] & 0xfcU) != 0U)
    {
        return false;
    }
    size_t used = (size_t)record[6] | (size_t)record[7] << 8U;
    if (used == 0U || used > CONFIG_RECORD_PAYLOAD_MAX ||
        used > capacity - CONFIG_RECORD_HEADER_SIZE ||
        record_crc(record, used) != read_u32(record + 12U))
    {
        return false;
    }
    *generation = read_u32(record + 8U);
    *length = used;
    return true;
}

int config_record_select(const uint8_t *first, const uint8_t *second, size_t capacity)
{
    uint32_t a = 0U, b = 0U;
    size_t length;
    bool valid_a = config_record_read(first, capacity, &a, &length);
    bool valid_b = config_record_read(second, capacity, &b, &length);
    if (!valid_a)
    {
        return valid_b ? 1 : -1;
    }
    if (!valid_b)
    {
        return 0;
    }
    uint32_t difference = b - a;
    return difference != 0U && difference < UINT32_C(0x80000000) ? 1 : 0;
}
