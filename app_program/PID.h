#ifndef PID_H
#define PID_H

typedef struct
{
    float kp;
    float ki;
    float kd; 

    float integral;
    float p_error;

    float output_min;
    float output_max;
}PID_Controller;

void pid_init(
    PID_Controller *pid,
    float kp,
    float ki,
    float kd,
    float output_min,
    float outpu_max
);

float pid_update(
    PID_Controller *pid,
    float target,
    float actual,
    float dt
);

void pid_reset(PID_Controller *pid);

#endif
