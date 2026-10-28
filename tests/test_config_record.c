#include "config_record.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    uint8_t slots[2][4096], staged[CONFIG_RECORD_PROGRAM_SIZE];
    const uint8_t first[] = {0, 1, 0, 255, 7};
    const uint8_t second[] = {8, 0, 7, 0, 6, 0, 5};
    memset(slots, 0xff, sizeof(slots));
    assert(config_record_select(slots[0], slots[1], 4096) == -1);
    assert(config_record_encode(slots[0], first, sizeof(first), UINT32_MAX));
    assert(config_record_select(slots[0], slots[1], 4096) == 0);
    assert(config_record_encode(staged, second, sizeof(second), 0));
    /* Simulated power interruption at every byte of the new record. The old
     * sector always remains valid; only a complete CRC-valid record replaces it. */
    for (size_t cut = 0; cut < CONFIG_RECORD_HEADER_SIZE + sizeof(second); ++cut)
    {
        memset(slots[1], 0xff, 4096);
        memcpy(slots[1], staged, cut);
        assert(config_record_select(slots[0], slots[1], 4096) == 0);
    }
    memcpy(slots[1], staged, sizeof(staged));
    assert(config_record_select(slots[0], slots[1], 4096) == 1); /* wrap */
    for (size_t byte = 0; byte < CONFIG_RECORD_HEADER_SIZE + sizeof(second); ++byte)
    {
        for (unsigned bit = 0; bit < 8; ++bit)
        {
            slots[1][byte] ^= (uint8_t)(1U << bit);
            assert(config_record_select(slots[0], slots[1], 4096) == 0);
            slots[1][byte] ^= (uint8_t)(1U << bit);
        }
    }
    uint32_t generation;
    size_t length;
    assert(config_record_read(slots[1], 4096, &generation, &length));
    assert(generation == 0 && length == sizeof(second));
    assert(!memcmp(slots[1] + CONFIG_RECORD_HEADER_SIZE, second, length));
    assert(!config_record_read(slots[1], 17, &generation, &length));
    assert(!config_record_encode(staged, first, 0, 1));
    assert(!config_record_encode(staged, first, CONFIG_RECORD_PAYLOAD_MAX + 1, 1));
    uint8_t maximum[CONFIG_RECORD_PAYLOAD_MAX] = {0};
    assert(config_record_encode(staged, maximum, sizeof(maximum), 1));
    assert(config_record_read(staged, sizeof(staged), &generation, &length));
    assert(length == sizeof(maximum));
    puts("Config records: torn writes, bit corruption, generation wrap, binary zeros and bounded "
         "sizes passed.");
    return 0;
}
