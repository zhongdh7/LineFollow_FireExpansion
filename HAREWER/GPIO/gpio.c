#include "gpio.h"

/**************************************************************************
Pure pin-header wiring, no expansion-board peripherals.

Motor direction:
    AIN1 = PA4, AIN2 = PA5
    BIN1 = PB8, BIN2 = PB9
    STBY on the green TB6612 board is tied to 5V, not controlled by MCU.

Line sensor (Yeabot LineFollower-8CH, 8 channels):
    X1 -> PB5
    X2 -> PB12
    X3 -> PA8
    X4 -> PB13
    X5 -> PB14
    X6 -> PA9
    X7 -> PA10
    X8 -> PA11

    PA9/PA10 are USART1 TX/RX: free only while USE_SERIAL is 0 (default).
    PA11 is 5V tolerant (PA0..PA7, PB0/PB1 are not), which is what a 5V
    module needs; the OpenMV placeholder on PA11/PA12 is not implemented
    anywhere, so X8 takes PA11 and PA12 stays free.

Reserved:
    Debug UART (optional) uses PA9/PA10 -- conflicts with X6/X7.
    OpenMV placeholder: PA11 is now X8, PA12 remains free.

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
Eight probes, one bit each, bit0 leftmost (or X1 .. X8 in module order).
Black = 0, white = 1. The module's outputs are compared against the pot
threshold on the module itself, so nothing here needs an ADC.

bit0 = X1 PB5
bit1 = X2 PB12
bit2 = X3 PA8
bit3 = X4 PB13
bit4 = X5 PB14
bit5 = X6 PA9
bit6 = X7 PA10
bit7 = X8 PA11

If the car steers the wrong way the module is mounted the other way
round: set LINE_REVERSE to 1 in main.c, which mirrors the bit order.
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
