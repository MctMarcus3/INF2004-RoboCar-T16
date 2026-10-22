#include "PID.h"
static int64_t clamp(int64_t value, int64_t low, int64_t high) {
    return value < low ? low : value > high ? high : value;
}
void pid_reset(PIDController *controller) {
    controller->previous_error = 0;
    controller->integral_term = 0;
    controller->has_previous = 0;
}
int32_t pid_update(PIDController *controller, const PIDConfig *config,
                   int32_t error_milli, uint32_t dt_us) {
    if (!dt_us || dt_us > 250000U || error_milli < -200000 || error_milli > 200000 ||
        config->output_min > 0 || config->output_max < 0 ||
        config->output_min < -100000 || config->output_max > 100000) {
        pid_reset(controller);
        return 0;
    }
    int64_t low = (int64_t)config->output_min * 1000;
    int64_t high = (int64_t)config->output_max * 1000;
    int64_t p = (int64_t)config->kp * error_milli;
    int64_t d = controller->has_previous
        ? (int64_t)config->kd * (error_milli - controller->previous_error) * 1000000 / dt_us : 0;
    int64_t old_i = config->ki ? clamp(controller->integral_term, low, high) : 0;
    int64_t candidate = clamp(old_i + (int64_t)config->ki * error_milli * dt_us / 1000000, low, high);
    int64_t output = p + candidate + d;
    if ((output > high && candidate > old_i) || (output < low && candidate < old_i)) {
        candidate = old_i;
        output = p + candidate + d;
    }
    controller->integral_term = (int32_t)candidate;
    controller->previous_error = error_milli;
    controller->has_previous = 1;
    return (int32_t)(clamp(output, low, high) / 1000);
}
