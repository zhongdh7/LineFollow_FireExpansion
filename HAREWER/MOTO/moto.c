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
