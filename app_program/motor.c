#include "buddy4_kernel.h"
#include "motor.h"
#include <stdatomic.h>
static atomic_ushort command_pair;

#define RP_RESETS_BASE        0x4000C000
#define RP_RESETS_RESET       (RP_RESETS_BASE + 0x00)
#define RP_RESETS_RESET_DONE  (RP_RESETS_BASE + 0x08)

#define RP_IO_BANK0_BASE      0x40014000
#define RP_GPIO8_CTRL         (RP_IO_BANK0_BASE + (8 * 8) + 4)
#define RP_GPIO9_CTRL         (RP_IO_BANK0_BASE + (8 * 9) + 4)
#define RP_GPIO10_CTRL        (RP_IO_BANK0_BASE + (8 * 10) + 4)
#define RP_GPIO11_CTRL        (RP_IO_BANK0_BASE + (8 * 11) + 4)

#define RP_PWM_BASE           0x40050000
#define PWM_CH4_CSR           (RP_PWM_BASE + (4 * 0x14) + 0x00)
#define PWM_CH4_CTR           (RP_PWM_BASE + (4 * 0x14) + 0x08)
#define PWM_CH4_CC            (RP_PWM_BASE + (4 * 0x14) + 0x0C)
#define PWM_CH4_TOP           (RP_PWM_BASE + (4 * 0x14) + 0x10)

#define PWM_CH5_CSR           (RP_PWM_BASE + (5 * 0x14) + 0x00)
#define PWM_CH5_CTR           (RP_PWM_BASE + (5 * 0x14) + 0x08)
#define PWM_CH5_CC            (RP_PWM_BASE + (5 * 0x14) + 0x0C)
#define PWM_CH5_TOP           (RP_PWM_BASE + (5 * 0x14) + 0x10)

#define PWM_TOP_VAL           6250 // 125MHz / 6250 = 20kHz PWM

void motor_init(void) {
    /* 1. Unreset PWM peripheral (bit 14) */
    out_w(RP_RESETS_RESET, in_w(RP_RESETS_RESET) & ~(1 << 14));
    while ((in_w(RP_RESETS_RESET_DONE) & (1 << 14)) == 0) {}

    /* 2. Configure GP8, 9, 10, 11 to Function 4 (PWM) */
    out_w(RP_GPIO8_CTRL, 4);
    out_w(RP_GPIO9_CTRL, 4);
    out_w(RP_GPIO10_CTRL, 4);
    out_w(RP_GPIO11_CTRL, 4);

    /* 3. Configure Slice 4 (GP8/GP9) */
    out_w(PWM_CH4_CTR, 0);
    out_w(PWM_CH4_TOP, PWM_TOP_VAL);
    out_w(PWM_CH4_CC, 0);
    out_w(PWM_CH4_CSR, 1); // Enable Slice 4

    /* 4. Configure Slice 5 (GP10/GP11) */
    out_w(PWM_CH5_CTR, 0);
    out_w(PWM_CH5_TOP, PWM_TOP_VAL);
    out_w(PWM_CH5_CC, 0);
    out_w(PWM_CH5_CSR, 1); // Enable Slice 5

    motor_stop();
}

void motor_set_speed(INT left_speed, INT right_speed) {
    if (left_speed > 100) left_speed = 100;
    if (left_speed < -100) left_speed = -100;
    if (right_speed > 100) right_speed = 100;
    if (right_speed < -100) right_speed = -100;
    atomic_store(&command_pair, (uint16_t)((uint8_t)left_speed |
                                         ((uint16_t)(uint8_t)right_speed << 8U)));

    UW duty_left = (UW)((left_speed >= 0 ? left_speed : -left_speed) * PWM_TOP_VAL / 100);
    UW duty_right = (UW)((right_speed >= 0 ? right_speed : -right_speed) * PWM_TOP_VAL / 100);

    /* Left Motor (M1: GP8=A, GP9=B) */
    if (left_speed > 0) {
        out_w(PWM_CH4_CC, (0 << 16) | (duty_left & 0xFFFF)); // Forward: M1A=PWM, M1B=0
    } else if (left_speed < 0) {
        out_w(PWM_CH4_CC, ((duty_left & 0xFFFF) << 16) | 0); // Reverse: M1A=0, M1B=PWM
    } else {
        out_w(PWM_CH4_CC, 0); // Brake: M1A=0, M1B=0
    }

    /* Right Motor (M2: GP10=A, GP11=B) */
    if (right_speed > 0) {
        out_w(PWM_CH5_CC, (0 << 16) | (duty_right & 0xFFFF)); // Forward: M2A=PWM, M2B=0
    } else if (right_speed < 0) {
        out_w(PWM_CH5_CC, ((duty_right & 0xFFFF) << 16) | 0); // Reverse: M2A=0, M2B=PWM
    } else {
        out_w(PWM_CH5_CC, 0); // Brake: M2A=0, M2B=0
    }
}

void motor_stop(void) {
    atomic_store(&command_pair, 0);
    out_w(PWM_CH4_CC, 0);
    out_w(PWM_CH5_CC, 0);
}

void motor_get_command(int8_t *left, int8_t *right) {
    uint16_t pair = atomic_load(&command_pair);
    unsigned l = pair & 255U, r = pair >> 8U;
    *left = (int8_t)(l <= 127U ? (int)l : (int)l - 256);
    *right = (int8_t)(r <= 127U ? (int)r : (int)r - 256);
}
