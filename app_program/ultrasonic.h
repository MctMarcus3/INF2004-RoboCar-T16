/* drivers/ultrasonic.h */
#ifndef ULTRASONIC_H_
#define ULTRASONIC_H_
#include <tk/tkernel.h>

void ultrasonic_init(void);
INT  ultrasonic_ping_cm(void); /* Returns distance in cm, or -1 on timeout/disconnected */

#endif
