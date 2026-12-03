#ifndef __PID_H
#define __PID_H

/* Feed-forward gain: PWM = SPEED_KFF * target + incremental PI.
   At target 20 counts/10ms this gives about 3600 PWM, which is close
   to the steady-state output of the working speed loop. The PI then
   only has to trim the left/right difference. */
#ifndef SPEED_KFF
#define SPEED_KFF 360.0f
#endif

typedef struct
{
    float kp;
    float ki;
    int target;
    int measured;
    float output;
    int last_error;
    int out_max;
} SpeedPID;

void SpeedPID_Init(SpeedPID *pid, float kp, float ki, int out_max);
void SpeedPID_Reset(SpeedPID *pid);
int SpeedPID_Update(SpeedPID *pid, int measured);

#endif
