#include "gpio.h"

/**************************************************************************
Pure pin-header wiring, no expansion-board peripherals.

Motor direction:
    AIN1 = PA4, AIN2 = PA5
    BIN1 = PB8, BIN2 = PB9
    STBY on the green TB6612 board is tied to 5V, not controlled by MCU.

Line sensor:
    OUT1 -> PB5
    OUT2 -> PB12
    OUT3 -> PA8
    OUT4 -> PB13
    OUT5 -> PB14

PA9/PA10 are now USART1 debug TX/RX to the onboard CH340.

Button:
    PB15, onboard expansion-board button, active high.

OLED:
    Expansion-board OLED socket on PB6 (SCL) / PB7 (SDA).
    Software I2C, handled in HAREWER/OLED.

Reserved:
    OpenMV uses PA11/PA12.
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

    /* OUT3 PA8 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* OUT1 PB5, OUT2 PB12, OUT4 PB13, OUT5 PB14 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/**************************************************************************
The sensor module is mounted with OUT5 on the physical left and OUT1
on the physical right, so the bits are mapped in that order. bit0 is
the leftmost sensor and bit4 is the rightmost sensor.

bit0 = OUT5 PB14 (physical left)
bit1 = OUT4 PB13
bit2 = OUT3 PA8
bit3 = OUT2 PB12
bit4 = OUT1 PB5  (physical right)
White = 1, black = 0.
**************************************************************************/
u8 Sensor_Read(void)
{
    u8 value = 0;

    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_14)) value |= 0x01;
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_13)) value |= 0x02;
    if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_8))  value |= 0x04;
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_12)) value |= 0x08;
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_5))  value |= 0x10;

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
