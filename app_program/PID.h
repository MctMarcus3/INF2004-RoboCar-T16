#include "PID.h"

void pid_init(
    PID_Controller *pid,
    float kp,
    float ki,
    float kd,
    float output_min,
    float outpu_max
)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    pid->integral =  0.0f;
    pid->p_error = 0.0f;
    
    pid->output_min = output_min;
    pid->output_max = output_max;
}

void pid_update(
    PID_Controller *pid,
    float target,
    float actual,
    float dt
)
{
    float error;
    float derivative;
    float output;

    error = target - actual;

    //Integral
    pid->integral += error * dt;

    //Derivative
    derivative = (error - pid->p_error)/dt;

    //PID eqn
    ouput =
        pid->kp * error +
        pid->ki * pid->integral + 
        pid->kd * derivative;

    //limit output
    if (output > pid->output_max) output = pid->output_max;

    if (output < pid->output_min) output = pid->output_min;

    pid->previous_error = error;
    
    return output;
}

void pid_reset(PID_Controller *pid)
{
    pid->integral = 0.0f;
    pid->p_error = 0.0f;
}