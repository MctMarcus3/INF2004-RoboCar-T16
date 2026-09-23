#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdint.h>

void ultrasonic_init(void);

float ultrasonic_get_distance_cm(void);

#endif