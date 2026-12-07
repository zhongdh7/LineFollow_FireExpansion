#include "pid.h"

/**************************************************************************
Incremental speed PI

Bias = Target - Measured
Pwm += Kp * (Bias - Last_Bias) + Ki * Bias
Pwm is clamped to +/- out_max.

This matches the WHEELTEC speed-loop example. It does not need a
separate integral term because the PWM output itself accumulates.
**************************************************************************/

void SpeedPID_Init(SpeedPID *pid, float kp, float ki, int out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->target = 0;
    pid->measured = 0;
    pid->output = 0.0f;
    pid->last_error = 0;
    pid->out_max = out_max;
}

void SpeedPID_Reset(SpeedPID *pid)
{
    pid->target = 0;
    pid->measured = 0;
    pid->output = 0.0f;
    pid->last_error = 0;
}

int SpeedPID_Update(SpeedPID *pid, int measured)
{
    float error;
    float out;
    float limit = (float)pid->out_max;

    pid->measured = measured;

    /* Target 0 means stop: do not let the incremental output keep a
       residual PWM that makes the wheel creep. */
    if (pid->target == 0)
    {
        pid->output = 0.0f;
        pid->last_error = 0;
        return 0;
    }

    error = pid->target - measured;

    pid->output += pid->kp * (error - pid->last_error) + pid->ki * error;

    /* Clamp the PI accumulator itself, not only the final output, so a
       saturated wheel does not build a huge integrator. */
    if (pid->output > limit)  pid->output = limit;
    if (pid->output < -limit) pid->output = -limit;

    /* Feed-forward gives both wheels the same base PWM immediately at
       start-up. The PI then trims the left/right difference. */
    out = pid->output + SPEED_KFF * pid->target;

    if (out > limit)  out = limit;
    if (out < -limit) out = -limit;

    pid->last_error = error;

    return (int)out;
}
