#include "moto.h"

/* A channel: AIN1 = PA4, AIN2 = PA5 */
#define AIN1_H() GPIO_SetBits(GPIOA, GPIO_Pin_4)
#define AIN1_L() GPIO_ResetBits(GPIOA, GPIO_Pin_4)
#define AIN2_H() GPIO_SetBits(GPIOA, GPIO_Pin_5)
#define AIN2_L() GPIO_ResetBits(GPIOA, GPIO_Pin_5)

/* B channel: BIN1 = PB8, BIN2 = PB9 */
#define BIN1_H() GPIO_SetBits(GPIOB, GPIO_Pin_8)
#define BIN1_L() GPIO_ResetBits(GPIOB, GPIO_Pin_8)
#define BIN2_H() GPIO_SetBits(GPIOB, GPIO_Pin_9)
#define BIN2_L() GPIO_ResetBits(GPIOB, GPIO_Pin_9)

#define MOTOR_A_REVERSE 1
#define MOTOR_B_REVERSE 1

void Motor_Set(u8 motor, int speed)
{
    int pwm;
    u8 forward;

    if (speed > 7199)  speed = 7199;
    if (speed < -7199) speed = -7199;
    pwm = (speed >= 0) ? speed : -speed;

    if (motor == MOTOR_A)
    {
        forward = (speed >= 0) ? 1 : 0;
#if MOTOR_A_REVERSE
        forward = !forward;
#endif
        if (forward) { AIN1_L(); AIN2_H(); }
        else         { AIN1_H(); AIN2_L(); }
        TIM_SetCompare3(TIM2, pwm);
    }
    else if (motor == MOTOR_B)
    {
        forward = (speed >= 0) ? 1 : 0;
#if MOTOR_B_REVERSE
        forward = !forward;
#endif
        if (forward) { BIN1_L(); BIN2_H(); }
        else         { BIN1_H(); BIN2_L(); }
        TIM_SetCompare4(TIM2, pwm);
    }
}

void Motor_Stop(void)
{
    TIM_SetCompare3(TIM2, 0);
    TIM_SetCompare4(TIM2, 0);
    AIN1_L(); AIN2_L();
    BIN1_L(); BIN2_L();
}

/* Park the bridge in SHORT BRAKE and keep it there (H2).
   TB6612FNG truth table (STBY = H):
       IN1  IN2  PWM      output state of the A channel
       H    H    x        short brake - both terminals pulled low
       L    L    x        stop / high impedance - the car coasts, can be pushed
       H    L    H        forward,  L        brake
       L    H    H        reverse,  L        brake
   The previous version drove IN1 = IN2 = PWM = 0, which is the L/L row: high
   impedance. That is coasting, not holding - the only thing keeping the car
   still was the 30:1 gearbox and static friction, and after the 120ms of
   Motor_Brake the axle was electrically free again. Now the bridge is left in
   the H/H short-brake row so the motor terminals stay shorted through the
   low-side FETs, which is a real (dynamic) brake and makes the car hard to
   push. TIM2 is stopped and PB10/PB11 are taken back as plain push-pull
   outputs driven HIGH, so the state no longer depends on the timer and
   cannot be undone by a stray compare write.
   Field check: after the car reports DONE, push it gently by hand - it must
   feel noticeably stiff; if it rolls freely the Hold did not take effect
   (check STBY, VM and that PB10/PB11 are high).
   pwm_init() must run again before the wheels are used again (Task_Start
   does that); Motor_Stop() - not Hold - is the "let it coast" action. */
void Motor_Hold(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    AIN1_H(); AIN2_H();
    BIN1_H(); BIN2_H();

    TIM_SetCompare3(TIM2, 7199);
    TIM_SetCompare4(TIM2, 7199);
    TIM_Cmd(TIM2, DISABLE);

    /* Hand the PWM pins back as GPIO driven high: PWM = 100% keeps the
       H/H row conducting, so the short across the motor never opens. */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
    GPIO_SetBits(GPIOB, GPIO_Pin_10 | GPIO_Pin_11);
}

/* Short brake: both inputs high shorts the motor terminals through the
   H-bridge, so the wheel stops in a few tens of ms instead of coasting.
   PWM is set to full so the bridge actually conducts. */
void Motor_Brake(u8 motor)
{
    if (motor == MOTOR_A)
    {
        AIN1_H(); AIN2_H();
        TIM_SetCompare3(TIM2, 7199);
    }
    else if (motor == MOTOR_B)
    {
        BIN1_H(); BIN2_H();
        TIM_SetCompare4(TIM2, 7199);
    }
}
