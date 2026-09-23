#include "encoder.h"

#include <stdbool.h>
#include <stdint.h>

#include "hardware/gpio.h"
#include "pico/stdlib.h"

/*
 * ------------------------------------------------------------
 * GPIO assignments
 * ------------------------------------------------------------
 */

#define LEFT_ENCODER_A_PIN   6U
#define LEFT_ENCODER_B_PIN   26U

#define RIGHT_ENCODER_A_PIN  28U
#define RIGHT_ENCODER_B_PIN  27U


/*
 * ------------------------------------------------------------
 * Mechanical constants
 * ------------------------------------------------------------
 *
 * IMPORTANT:
 * Replace these values with your real motor/encoder values.
 */

#define WHEEL_DIAMETER_M          0.065F
#define ENCODER_COUNTS_PER_REV    20.0F

#define PI_F                      3.14159265F


/*
 * ------------------------------------------------------------
 * Encoder state
 * ------------------------------------------------------------
 */

static volatile int32_t left_count = 0;
static volatile int32_t right_count = 0;

static int32_t previous_left_count = 0;
static int32_t previous_right_count = 0;

static float left_speed_mps = 0.0F;
static float right_speed_mps = 0.0F;

static float left_distance_m = 0.0F;
static float right_distance_m = 0.0F;


/*
 * ------------------------------------------------------------
 * Quadrature decoding
 * ------------------------------------------------------------
 *
 * We store the previous AB state:
 *
 * 00
 * 01
 * 11
 * 10
 *
 * and compare it with the new state.
 */

static uint8_t left_previous_state = 0U;
static uint8_t right_previous_state = 0U;


/*
 * Quadrature lookup table.
 *
 * Index:
 *
 * previous_state << 2 | current_state
 *
 * Values:
 *
 * +1 = forward
 * -1 = reverse
 *  0 = no valid movement
 */

static const int8_t quadrature_table[16] =
{
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};


/*
 * ------------------------------------------------------------
 * GPIO interrupt callback
 * ------------------------------------------------------------
 */

static void encoder_gpio_callback(uint gpio,
                                  uint32_t events)
{
    (void)events;

    if ((gpio == LEFT_ENCODER_A_PIN) ||
        (gpio == LEFT_ENCODER_B_PIN))
    {
        uint8_t current_state =
            (uint8_t)(
                (gpio_get(LEFT_ENCODER_A_PIN) << 1U) |
                 gpio_get(LEFT_ENCODER_B_PIN)
            );

        uint8_t index =
            (uint8_t)(
                (left_previous_state << 2U) |
                 current_state
            );

        left_count += quadrature_table[index];

        left_previous_state = current_state;
    }

    if ((gpio == RIGHT_ENCODER_A_PIN) ||
        (gpio == RIGHT_ENCODER_B_PIN))
    {
        uint8_t current_state =
            (uint8_t)(
                (gpio_get(RIGHT_ENCODER_A_PIN) << 1U) |
                 gpio_get(RIGHT_ENCODER_B_PIN)
            );

        uint8_t index =
            (uint8_t)(
                (right_previous_state << 2U) |
                 current_state
            );

        right_count += quadrature_table[index];

        right_previous_state = current_state;
    }
}


/*
 * ------------------------------------------------------------
 * Initialization
 * ------------------------------------------------------------
 */

void encoder_init(void)
{
    gpio_init(LEFT_ENCODER_A_PIN);
    gpio_set_dir(LEFT_ENCODER_A_PIN, GPIO_IN);

    gpio_init(LEFT_ENCODER_B_PIN);
    gpio_set_dir(LEFT_ENCODER_B_PIN, GPIO_IN);

    gpio_init(RIGHT_ENCODER_A_PIN);
    gpio_set_dir(RIGHT_ENCODER_A_PIN, GPIO_IN);

    gpio_init(RIGHT_ENCODER_B_PIN);
    gpio_set_dir(RIGHT_ENCODER_B_PIN, GPIO_IN);


    /*
     * Enable pull-ups.
     *
     * This is useful if the encoder outputs are open-collector.
     * If your encoder has push-pull outputs, it is still usually harmless.
     */
    gpio_pull_up(LEFT_ENCODER_A_PIN);
    gpio_pull_up(LEFT_ENCODER_B_PIN);

    gpio_pull_up(RIGHT_ENCODER_A_PIN);
    gpio_pull_up(RIGHT_ENCODER_B_PIN);


    /*
     * Read initial states.
     */

    left_previous_state =
        (uint8_t)(
            (gpio_get(LEFT_ENCODER_A_PIN) << 1U) |
             gpio_get(LEFT_ENCODER_B_PIN)
        );

    right_previous_state =
        (uint8_t)(
            (gpio_get(RIGHT_ENCODER_A_PIN) << 1U) |
             gpio_get(RIGHT_ENCODER_B_PIN)
        );


    /*
     * Enable interrupts for both rising and falling edges.
     */

    gpio_set_irq_enabled_with_callback(
        LEFT_ENCODER_A_PIN,
        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
        true,
        &encoder_gpio_callback
    );

    gpio_set_irq_enabled(
        LEFT_ENCODER_B_PIN,
        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
        true
    );

    gpio_set_irq_enabled(
        RIGHT_ENCODER_A_PIN,
        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
        true
    );

    gpio_set_irq_enabled(
        RIGHT_ENCODER_B_PIN,
        GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL,
        true
    );

    encoder_reset();
}


/*
 * ------------------------------------------------------------
 * Reset encoder state
 * ------------------------------------------------------------
 */

void encoder_reset(void)
{
    left_count = 0;
    right_count = 0;

    previous_left_count = 0;
    previous_right_count = 0;

    left_speed_mps = 0.0F;
    right_speed_mps = 0.0F;

    left_distance_m = 0.0F;
    right_distance_m = 0.0F;
}


/*
 * ------------------------------------------------------------
 * Convert counts to metres
 * ------------------------------------------------------------
 */

static float counts_to_distance(int32_t counts)
{
    const float wheel_circumference =
        PI_F * WHEEL_DIAMETER_M;

    return
        ((float)counts / ENCODER_COUNTS_PER_REV)
        * wheel_circumference;
}


/*
 * ------------------------------------------------------------
 * Periodic update
 * ------------------------------------------------------------
 */

void encoder_update(float dt_s)
{
    int32_t current_left_count;
    int32_t current_right_count;

    int32_t left_delta;
    int32_t right_delta;

    if (dt_s <= 0.0F)
    {
        return;
    }

    current_left_count = left_count;
    current_right_count = right_count;

    left_delta =
        current_left_count - previous_left_count;

    right_delta =
        current_right_count - previous_right_count;


    left_distance_m =
        counts_to_distance(current_left_count);

    right_distance_m =
        counts_to_distance(current_right_count);


    left_speed_mps =
        counts_to_distance(left_delta) / dt_s;

    right_speed_mps =
        counts_to_distance(right_delta) / dt_s;


    previous_left_count = current_left_count;
    previous_right_count = current_right_count;
}


/*
 * ------------------------------------------------------------
 * Getters
 * ------------------------------------------------------------
 */

int32_t encoder_get_left_count(void)
{
    return left_count;
}

int32_t encoder_get_right_count(void)
{
    return right_count;
}

float encoder_get_left_distance(void)
{
    return left_distance_m;
}

float encoder_get_right_distance(void)
{
    return right_distance_m;
}

float encoder_get_left_speed(void)
{
    return left_speed_mps;
}

float encoder_get_right_speed(void)
{
    return right_speed_mps;
}