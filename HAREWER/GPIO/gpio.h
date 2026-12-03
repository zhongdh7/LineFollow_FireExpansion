#ifndef __GPIO_H
#define __GPIO_H

#include "stm32f10x.h"

void Gpio_Init(void);
void Sensor_Init(void);
u8 Sensor_Read(void);
void Button_Init(void);
u8 Button_Read(void);

#endif
