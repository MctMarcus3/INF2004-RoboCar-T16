#ifndef ROBOCAR_PID_H
#define ROBOCAR_PID_H
#include <stdint.h>
/* Gains 0..65.535, step 0.001. Inputs/outputs: milliunits. Time: us.
 * Error +/-200000, output +/-100000; valid interval 1..250000 us. */
typedef struct {
    uint16_t kp, ki, kd;
    signed int output_min : 18;
    signed int output_max : 18;
} PIDConfig;
typedef struct {
    signed int previous_error : 19;
    signed int integral_term : 28; /* +/-100000000 microunits */
    unsigned int has_previous : 1;
} PIDController;
void pid_reset(PIDController *controller);
/* Anti-windup, bounded I, no first-sample D. ki=0 clears I.
 * Reset before first use. Invalid ranges/intervals reset and return zero. */
int32_t pid_update(PIDController *controller, const PIDConfig *config,
                   int32_t error_milli, uint32_t dt_us);
#endif
