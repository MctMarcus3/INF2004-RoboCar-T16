#ifndef PID_H
#define PID_H

typedef struct 
{
    float kp;
    float ki;
    float kd;

    float integral;
    float previous_error;

    float output_min;
    float output_max;
} pid_t;

void pid_init(pid_t *pid,
            float kp,
            float ki,
            float kd,
            float output_min,
            float output_max);

float pid_update(pid_t *pid,
                float target,
                float measured,
                float dt);

void pid_reset(pid_t *pid);

#endif
