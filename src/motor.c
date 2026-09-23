#include "motor.h"

#include <stdint.h>

#include "hardware/pwm.h"
#include "pico/stdlib.h"

#define LEFT_MOTOR_A_PIN   11U
#define LEFT_MOTOR_B_PIN   10U

#define RIGHT_MOTOR_A_PIN   9U
#define RIGHT_MOTOR_B_PIN   8U

#define PWM_WRAP 10000U


static float clamp_command(float command)
{
    if (command > 1.0F)
    {
        return 1.0F;
    }

    if (command < -1.0F)
    {
        return -1.0F;
    }

    return command;
}


static uint16_t command_to_pwm(float command)
{
    float magnitude;

    if (command < 0.0F)
    {
        magnitude = -command;
    }
    else
    {
        magnitude = command;
    }

    return (uint16_t)(magnitude * (float)PWM_WRAP);
}


static void motor_pwm_pin_init(uint pin)
{
    uint slice;

    gpio_set_function(pin, GPIO_FUNC_PWM);

    slice = pwm_gpio_to_slice_num(pin);

    pwm_set_wrap(slice, PWM_WRAP);
    pwm_set_gpio_level(pin, 0U);

    pwm_set_enabled(slice, true);
}


void motor_init(void)
{
    motor_pwm_pin_init(LEFT_MOTOR_A_PIN);
    motor_pwm_pin_init(LEFT_MOTOR_B_PIN);

    motor_pwm_pin_init(RIGHT_MOTOR_A_PIN);
    motor_pwm_pin_init(RIGHT_MOTOR_B_PIN);

    motor_stop();
}


void motor_set_left(float command)
{
    uint16_t pwm_level;

    command = clamp_command(command);
    pwm_level = command_to_pwm(command);

    if (command > 0.0F)
    {
        pwm_set_gpio_level(LEFT_MOTOR_A_PIN, pwm_level);
        pwm_set_gpio_level(LEFT_MOTOR_B_PIN, 0U);
    }
    else if (command < 0.0F)
    {
        pwm_set_gpio_level(LEFT_MOTOR_A_PIN, 0U);
        pwm_set_gpio_level(LEFT_MOTOR_B_PIN, pwm_level);
    }
    else
    {
        pwm_set_gpio_level(LEFT_MOTOR_A_PIN, 0U);
        pwm_set_gpio_level(LEFT_MOTOR_B_PIN, 0U);
    }
}


void motor_set_right(float command)
{
    uint16_t pwm_level;

    command = clamp_command(command);
    pwm_level = command_to_pwm(command);

    if (command > 0.0F)
    {
        pwm_set_gpio_level(RIGHT_MOTOR_A_PIN, pwm_level);
        pwm_set_gpio_level(RIGHT_MOTOR_B_PIN, 0U);
    }
    else if (command < 0.0F)
    {
        pwm_set_gpio_level(RIGHT_MOTOR_A_PIN, 0U);
        pwm_set_gpio_level(RIGHT_MOTOR_B_PIN, pwm_level);
    }
    else
    {
        pwm_set_gpio_level(RIGHT_MOTOR_A_PIN, 0U);
        pwm_set_gpio_level(RIGHT_MOTOR_B_PIN, 0U);
    }
}


void motor_stop(void)
{
    motor_set_left(0.0F);
    motor_set_right(0.0F);
}