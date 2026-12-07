#include "gpio.h"

/**************************************************************************
Pure pin-header wiring, no expansion-board peripherals.

Motor direction:
    AIN1 = PA4, AIN2 = PA5
    BIN1 = PB8, BIN2 = PB9
    STBY on the green TB6612 board is tied to 5V, not controlled by MCU.

Line sensor (8-channel parallel GPIO, X1..X8 left to right):
    X1 -> PB5  (LED header J21)
    X2 -> PB12 (General IO3 J20)
    X3 -> PA8  (Comm header 4)
    X4 -> PB13 (J31 pin 10)
    X5 -> PB14 (J31 pin 9)
    X6 -> PA9  (Comm header 3)
    X7 -> PA10 (Comm header 3)
    X8 -> PA11 (Comm header 3)

PA9/PA10/PA11 are used by the 8-channel line sensor (USART1 debug disabled;
remove CH340 J5 7-8 / 9-10 jumpers if installed).

Button:
    PB15, onboard expansion-board button, active high.

OLED:
    Expansion-board OLED socket on PB6 (SCL) / PB7 (SDA).
    Software I2C, handled in HAREWER/OLED.
**************************************************************************/

void Gpio_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    /* AIN1 PA4, AIN2 PA5 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_4 | GPIO_Pin_5;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* BIN1 PB8, BIN2 PB9 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_ResetBits(GPIOA, GPIO_Pin_4 | GPIO_Pin_5);
    GPIO_ResetBits(GPIOB, GPIO_Pin_8 | GPIO_Pin_9);
}

void Sensor_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB, ENABLE);

    /* X3 PA8, X6 PA9, X7 PA10, X8 PA11 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* X1 PB5, X2 PB12, X4 PB13, X5 PB14 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/**************************************************************************
8-channel line sensor mapping (bit0 = X1 physical left .. bit7 = X8 right).
If mounted inverted (X8 on left), set LINE_REVERSE to 1 in USER/main.c.

bit0 = X1 PB5
bit1 = X2 PB12
bit2 = X3 PA8
bit3 = X4 PB13
bit4 = X5 PB14
bit5 = X6 PA9
bit6 = X7 PA10
bit7 = X8 PA11
White = 1, black = 0.
**************************************************************************/
u8 Sensor_Read(void)
{
    u8 value = 0;

    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_5))  value |= 0x01;
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_12)) value |= 0x02;
    if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_8))  value |= 0x04;
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_13)) value |= 0x08;
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_14)) value |= 0x10;
    if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_9))  value |= 0x20;
    if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_10)) value |= 0x40;
    if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_11)) value |= 0x80;

    return value;
}

void Button_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

u8 Button_Read(void)
{
    return GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_15);
}
