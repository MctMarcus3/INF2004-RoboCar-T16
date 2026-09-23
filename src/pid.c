#include "pid.h"

void pid_init(pid_t *pid,
            float kp,
            float ki,
            float kd,
            float output_min,
            float output_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->integral = 0.0f;
    pid->previous_error = 0.0f;

    pid->output_min = output_min;
    pid->output_max = output_max;
}

float pid_update(pid_t *pid, float target, float measured, float dt){
    float error;
    float derivative;
    float output;

    error = target - measured;

    pid->integral += error * dt;

    derivative = (error - pid->previous_error)/dt;

    output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);

    if(output > pid->output_max){output = pid->output_max;}

    else if(output < pid->output_min){output = pid->output_min;}

    return output;
}

void pid_reset(pid_t *pid){
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
}