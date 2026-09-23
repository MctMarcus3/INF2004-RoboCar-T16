#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

typedef struct
{
    int32_t left_count;
    int32_t right_count;

    float left_distance_m;
    float right_distance_m;

    float left_speed_mps;
    float right_speed_mps;
} encoder_data_t;

void encoder_init(void);

void encoder_reset(void);

void encoder_update(float dt_s);

int32_t encoder_get_left_count(void);

int32_t encoder_get_right_count(void);

float encoder_get_left_distance(void);

float encoder_get_right_distance(void);

float encoder_get_left_speed(void);

float encoder_get_right_speed(void);

#endif