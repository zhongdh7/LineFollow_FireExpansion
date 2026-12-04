#ifndef __MOTO_H
#define __MOTO_H

#include "stm32f10x.h"

#define MOTOR_A 1
#define MOTOR_B 2

void Motor_Set(u8 motor, int speed);
void Motor_Stop(void);
void Motor_Hold(void);
void Motor_Brake(u8 motor);

#endif
