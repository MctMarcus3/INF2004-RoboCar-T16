#ifndef TEST_LSM303_DEVICE_H
#define TEST_LSM303_DEVICE_H
#include <tk/tkernel.h>
#define TD_UPDATE 1U
#define TD_EXCL 2U
#define TDN_I2C_EXEC 1
typedef struct
{
    UW sadr;
    SZ snd_size;
    UB *snd_data;
    SZ rcv_size;
    UB *rcv_data;
} T_I2C_EXEC;
ID tk_opn_dev(const UB *name, UINT mode);
ER tk_cls_dev(ID id, UINT option);
ER tk_swri_dev(ID id, int start, void *buffer, SZ size, SZ *actual_size);
ER i2c_write_reg(ID id, UW address, UW reg, UB value);
#endif
