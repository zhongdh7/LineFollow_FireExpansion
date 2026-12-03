#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f10x.h"

/* Encoder A is decoded in software on PB3/PB4 (EXTI3/EXTI4).
   JTAG is disabled and SWD (PA13/PA14) is kept for programming.
   PB3/PB4 are 5V tolerant.
   Encoder B stays on TIM3 CH1/CH2, PA6/PA7. */
#define ENCODER_A_SIGN  1
#define ENCODER_B_SIGN  1

void Encoder_Init_A_SW(void);
void Encoder_Init_TIM3(void);

int Encoder_Read_A_SW(void);
int Encoder_Read_TIM3(void);

/* Temporary diagnostics: raw PB3/PB4 levels and per-channel edge counts. */
u8  Encoder_Get_A_Raw(void);
u32 Encoder_Get_A_E0(void);
u32 Encoder_Get_A_E1(void);

#endif
