#include "encoder.h"

/**************************************************************************
Encoder A: software 4x quadrature on PB3/PB4, EXTI3/EXTI4.
Encoder B: TIM3 CH1/CH2, PA6/PA7.

PB3/PB4 are JTAG pins. JTAG is disabled here; SWD (PA13/PA14) is kept,
so ST-Link SWD programming still works. PB3/PB4 are 5V tolerant.

On an A edge (PB3): if A == B, count++, else count--.
On a B edge (PB4): if A != B, count++, else count--.
ENCODER_A_SIGN flips the direction if the A/B wires or motor direction
are opposite to the code's assumption.

ISR discipline (fixed 2026-12-04): each EXTI handler clears its pending bit
first and then samples the pins, so an edge arriving during the handler is
re-latched instead of being wiped; readers use save/restore PRIMASK rather
than __disable_irq()/__enable_irq() so an enclosing critical section stays
closed. Counting semantics are unchanged: A is still a software 4x decode on
PB3/PB4, B is still TIM3 encoder mode on PA6/PA7.
**************************************************************************/

static volatile int g_enc_a_sw = 0;
static volatile u32 g_enc_a_e0 = 0;
static volatile u32 g_enc_a_e1 = 0;

void Encoder_Init_A_SW(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    /* Free PB3/PB4 from JTAG; keep SWD for programming. */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3 | GPIO_Pin_4;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource3);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource4);

    EXTI_InitStructure.EXTI_Line = EXTI_Line3 | EXTI_Line4;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising_Falling;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI4_IRQn;
    NVIC_Init(&NVIC_InitStructure);

    g_enc_a_sw = 0;
}

void Encoder_Init_TIM3(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    TIM_ICInitTypeDef TIM_ICInitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Prescaler = 0;
    TIM_TimeBaseStructure.TIM_Period = 65535;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);

    TIM_EncoderInterfaceConfig(TIM3, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    TIM_ICStructInit(&TIM_ICInitStructure);
    TIM_ICInitStructure.TIM_ICFilter = 10;
    TIM_ICInit(TIM3, &TIM_ICInitStructure);

    TIM_SetCounter(TIM3, 0);
    TIM_Cmd(TIM3, ENABLE);
}

int Encoder_Read_A_SW(void)
{
    int count;
    u32 primask;

    /* Save/restore PRIMASK instead of __enable_irq().
       This function can be called from a context that already has interrupts
       masked (main.c Task_Start() wraps its state clearing in a TIM1 mask).
       A bare __enable_irq() would re-open that outer critical section early
       and expose half-cleared state; restoring the saved PRIMASK keeps the
       call transparent to the caller's interrupt state. */
    primask = __get_PRIMASK();
    __disable_irq();
    count = g_enc_a_sw;
    g_enc_a_sw = 0;
    __set_PRIMASK(primask);

    return count * ENCODER_A_SIGN;
}

int Encoder_Read_TIM3(void)
{
    int count;
    u32 primask;

    /* Same PRIMASK discipline as Encoder_Read_A_SW(): the read and the clear
       must not be split by an interrupt that also touches this counter.
       The read-to-clear window still costs at most one count if an edge
       lands inside it (see the encoder fix note for the bound); the counter
       is deliberately not read twice because adding the post-clear value
       would return those counts again on the next call (double count). */
    primask = __get_PRIMASK();
    __disable_irq();
    count = (short)TIM3->CNT;
    TIM3->CNT = 0;
    __set_PRIMASK(primask);

    return count * ENCODER_B_SIGN;
}

u8 Encoder_Get_A_Raw(void)
{
    u8 value = 0;

    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_3)) value |= 0x01;
    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_4)) value |= 0x02;

    return value;
}

u32 Encoder_Get_A_E0(void)
{
    return g_enc_a_e0;
}

u32 Encoder_Get_A_E1(void)
{
    return g_enc_a_e1;
}

void EXTI3_IRQHandler(void)
{
    u8 a;
    u8 b;

    /* Clear the pending bit BEFORE sampling the pins.
       If a new edge lands after this clear, hardware sets the pending bit
       again and the NVIC re-enters this handler once, so that edge is
       serviced too. Clearing after the two GPIO reads would instead wipe an
       edge that arrived between the reads and the clear - that edge would
       never be counted (a lost quadrature step, 2 counts at 4x).
       No double count: the increment below runs exactly once per handler
       entry, and hardware sets the pending bit only on a new edge. */
    EXTI_ClearITPendingBit(EXTI_Line3);

    a = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_3);
    b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_4);

    g_enc_a_e0++;
    if (a == b) g_enc_a_sw++;
    else        g_enc_a_sw--;
}

void EXTI4_IRQHandler(void)
{
    u8 a;
    u8 b;

    /* Same clear-first order as EXTI3; see the comment there. */
    EXTI_ClearITPendingBit(EXTI_Line4);

    a = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_3);
    b = GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_4);

    g_enc_a_e1++;
    if (a != b) g_enc_a_sw++;
    else        g_enc_a_sw--;
}
