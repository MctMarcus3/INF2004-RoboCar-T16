#include "buddy4_kernel.h"
#include "motor.h"
#include "robot_hardware.h"
#include <stdatomic.h>
static atomic_ushort command_pair;

#define RP_RESETS_BASE        0x4000C000
#define RP_RESETS_RESET       (RP_RESETS_BASE + 0x00)
#define RP_RESETS_RESET_DONE  (RP_RESETS_BASE + 0x08)

#define RP_IO_BANK0_BASE      0x40014000
#define GPIO_CTRL(pin)        (RP_IO_BANK0_BASE + ((pin) * 8U) + 4U)

#define RP_PWM_BASE           0x40050000
#define PWM_LEFT_BASE         (RP_PWM_BASE + (ROBOT_MOTOR_LEFT_A_PIN / 2U) * 0x14U)
#define PWM_RIGHT_BASE        (RP_PWM_BASE + (ROBOT_MOTOR_RIGHT_A_PIN / 2U) * 0x14U)
#define PWM_CSR               0x00U
#define PWM_DIV               0x04U
#define PWM_CTR               0x08U
#define PWM_CC                0x0cU
#define PWM_TOP               0x10U

#define PWM_TOP_VAL           6250 /* ~20 kHz at 125 MHz; period is TOP+1 */

void motor_init(void) {
    /* 1. Unreset PWM peripheral (bit 14) */
    out_w(RP_RESETS_RESET, in_w(RP_RESETS_RESET) & ~(1 << 14));
    while ((in_w(RP_RESETS_RESET_DONE) & (1 << 14)) == 0) {}

    /* Only motor slices are touched; GP12/PWM6 belongs to the servo. Zero
     * outputs before selecting GPIO PWM, with an explicit divide-by-one. */
    out_w(PWM_LEFT_BASE + PWM_CSR, 0);
    out_w(PWM_RIGHT_BASE + PWM_CSR, 0);
    motor_stop();
    out_w(GPIO_CTRL(ROBOT_MOTOR_LEFT_A_PIN), 4);
    out_w(GPIO_CTRL(ROBOT_MOTOR_LEFT_B_PIN), 4);
    out_w(GPIO_CTRL(ROBOT_MOTOR_RIGHT_A_PIN), 4);
    out_w(GPIO_CTRL(ROBOT_MOTOR_RIGHT_B_PIN), 4);
    out_w(PWM_LEFT_BASE + PWM_DIV, 1U << 4);
    out_w(PWM_LEFT_BASE + PWM_CTR, 0);
    out_w(PWM_LEFT_BASE + PWM_TOP, PWM_TOP_VAL);
    out_w(PWM_LEFT_BASE + PWM_CSR, 1);
    out_w(PWM_RIGHT_BASE + PWM_DIV, 1U << 4);
    out_w(PWM_RIGHT_BASE + PWM_CTR, 0);
    out_w(PWM_RIGHT_BASE + PWM_TOP, PWM_TOP_VAL);
    out_w(PWM_RIGHT_BASE + PWM_CSR, 1);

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

    /* Physical left motor (M2: GP10=A, GP11=B, PWM slice 5) */
    if (left_speed > 0) {
        out_w(PWM_LEFT_BASE + PWM_CC, duty_left & 0xFFFF);
    } else if (left_speed < 0) {
        out_w(PWM_LEFT_BASE + PWM_CC, (duty_left & 0xFFFF) << 16);
    } else {
        out_w(PWM_LEFT_BASE + PWM_CC, 0);
    }

    /* Physical right motor (M1: GP8=A, GP9=B, PWM slice 4) */
    if (right_speed > 0) {
        out_w(PWM_RIGHT_BASE + PWM_CC, duty_right & 0xFFFF);
    } else if (right_speed < 0) {
        out_w(PWM_RIGHT_BASE + PWM_CC, (duty_right & 0xFFFF) << 16);
    } else {
        out_w(PWM_RIGHT_BASE + PWM_CC, 0);
    }
}

void motor_stop(void) {
    atomic_store(&command_pair, 0);
    out_w(PWM_LEFT_BASE + PWM_CC, 0);
    out_w(PWM_RIGHT_BASE + PWM_CC, 0);
}

void motor_get_command(int8_t *left, int8_t *right) {
    uint16_t pair = atomic_load(&command_pair);
    unsigned l = pair & 255U, r = pair >> 8U;
    *left = (int8_t)(l <= 127U ? (int)l : (int)l - 256);
    *right = (int8_t)(r <= 127U ? (int)r : (int)r - 256);
}
