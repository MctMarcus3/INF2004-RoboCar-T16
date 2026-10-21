#ifndef LINE_SENSOR_H_
#define LINE_SENSOR_H_

#include "buddy4_kernel.h"

#define LINE_PIN_LEFT   2
#define LINE_PIN_RIGHT  16

void line_sensor_init(void);
/* Returns 1 if black line detected, 0 if white floor */
void line_sensor_read(UB *left_black, UB *right_black);

#endif /* LINE_SENSOR_H_ */
