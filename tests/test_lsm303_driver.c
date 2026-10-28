/* Exercise the real register driver against bounded I2C stubs, no hardware. */
#include "lsm303dlhc_utk.h"
#include <tk/device.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint8_t accel[6], magnetic[6], identity[3] = {'H', '4', '3'};
static unsigned opens, closes, writes, failure;
static uint64_t clock_us = 1000000;
uint64_t lsm303_test_time_us(void)
{
    return clock_us;
}
ER tk_dly_tsk(RELTIM ms)
{
    clock_us += (uint64_t)ms * 1000U;
    return E_OK;
}
ID tk_opn_dev(const UB *name, UINT mode)
{
    assert(!strcmp((const char *)name, "iica") && mode == (TD_UPDATE | TD_EXCL));
    ++opens;
    return failure == 1 ? E_SYS : 7;
}
ER tk_cls_dev(ID id, UINT option)
{
    assert(id == 7 && option == 0);
    ++closes;
    return E_OK;
}
ER i2c_write_reg(ID id, UW address, UW reg, UB value)
{
    static const unsigned addresses[] = {0x19, 0x19, 0x1e, 0x1e, 0x1e};
    static const unsigned registers[] = {0x20, 0x23, 0x00, 0x01, 0x02};
    static const unsigned values[] = {0x57, 0x98, 0x18, 0x20, 0x00};
    assert(id == 7 && writes < 5 && address == addresses[writes] && reg == registers[writes] &&
           value == values[writes]);
    ++writes;
    return failure == 4 ? E_SYS : E_OK;
}
ER tk_swri_dev(ID id, int start, void *buffer, SZ size, SZ *actual_size)
{
    T_I2C_EXEC *request = buffer;
    assert(id == 7 && start == TDN_I2C_EXEC && size == sizeof(*request));
    assert(request->snd_size == 1);
    *actual_size = failure == 3 ? 0U : size;
    if (failure == 2)
    {
        return E_SYS;
    }
    unsigned reg = *request->snd_data;
    const uint8_t *source;
    if (request->sadr == 0x19)
    {
        assert(reg == 0xa8 && request->rcv_size == 6); /* multi-byte, auto-increment */
        source = accel;
    }
    else
    {
        assert(request->sadr == 0x1e);
        assert((reg == 0x0a && request->rcv_size == 3) || (reg == 3 && request->rcv_size == 6));
        source = reg == 0x0a ? identity : magnetic;
    }
    memcpy(request->rcv_data, source, request->rcv_size);
    return E_OK;
}
static void put_word(uint8_t *buffer, int count, bool big_endian)
{
    uint16_t word = (uint16_t)count;
    buffer[big_endian ? 1 : 0] = (uint8_t)word;
    buffer[big_endian ? 0 : 1] = (uint8_t)(word >> 8U);
}
static void set_vectors(void)
{
    put_word(accel, -123 * 16, false);
    put_word(accel + 2, 250 * 16, false);
    put_word(accel + 4, 500 * 16, false);
    put_word(magnetic, 1100, true); /* X,Z,Y, NOT X,Y,Z */
    put_word(magnetic + 2, -980, true);
    put_word(magnetic + 4, 550, true);
}
int main(void)
{
    lsm303dlhc_t device = {0};
    assert(lsm303dlhc_init(&device, (const UB *)"iica"));
    assert(device.initialized && writes == 5 && opens == 1);
    set_vectors();
    lsm303dlhc_sample_t sample = {0};
    assert(lsm303dlhc_read(&device, &sample));
    assert(sample.valid && sample.timestamp_us == clock_us);
    assert(sample.ax_mg == -246 && sample.ay_mg == 500 && sample.az_mg == 1000);
    assert(sample.mx_mgauss == 1000 && sample.my_mgauss == 500 && sample.mz_mgauss == -1000);
    for (unsigned mode = 2; mode <= 3; ++mode)
    {
        failure = mode;
        assert(!lsm303dlhc_read(&device, &sample) && !sample.valid);
    }
    failure = 0;
    const int invalid[] = {-32768, -4096, -2049, 2048, 32767};
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
        {
            set_vectors();
            put_word(magnetic + axis * 2, invalid[i], true);
            assert(!lsm303dlhc_read(&device, &sample) && !sample.valid);
        }
    }
    set_vectors();
    put_word(magnetic, -2048, true);
    put_word(magnetic + 2, 2047, true);
    assert(lsm303dlhc_read(&device, &sample));
    assert(sample.mx_mgauss == -1861 && sample.mz_mgauss == 2088);
    lsm303dlhc_close(&device);
    assert(!device.initialized && closes == 1);
    assert(!lsm303dlhc_read(&device, &sample) && !sample.valid);
    failure = 1;
    assert(!lsm303dlhc_init(&device, (const UB *)"iica"));
    failure = 0;
    identity[0] = 'X';
    writes = 0;
    assert(!lsm303dlhc_init(&device, (const UB *)"iica") && closes == 2);
    identity[0] = 'H';
    failure = 4;
    assert(!lsm303dlhc_init(&device, (const UB *)"iica") && closes == 3);
    puts("LSM303 driver: real init/register writes, endian/axis/scaling, invalid magnetic output, "
         "I2C/short transfer failures and cleanup passed (I2C simulated).");
}
