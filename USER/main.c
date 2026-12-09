#include "stm32f10x.h"
#include <stdlib.h>

/**************************************************************************
Fire expansion board line-follow + speed PID

This project uses the expansion board only as a mounting/pin-header
breakout. It does NOT use the onboard TB6612 module.

Serial debug is disabled. PA9/PA10 are left unused. The OLED on the
expansion-board socket (PB6/PB7) is the debug display.

Pure pin-header wiring on the Fire expansion board; the green TB6612
board is external.

Motor control (all on expansion headers):
    PWMA PB10, AIN1 PA4, AIN2 PA5
    PWMB PB11, BIN1 PB8,  BIN2 PB9
    Green board STBY is tied to 5V on the green board itself.

Encoders:
    A: PB3/PB4, software 4x quadrature on EXTI3/EXTI4
       JTAG is disabled; SWD (PA13/PA14) is kept for programming.
       PB3/PB4 are 5V tolerant.
    B: PA6/PA7 (TIM3)

Line sensor (8-channel parallel GPIO, X1..X8 left to right):
    X1 PB5, X2 PB12, X3 PA8, X4 PB13, X5 PB14, X6 PA9, X7 PA10, X8 PA11
    (Set LINE_REVERSE to 1 if X8 is mounted on the physical left.)

OLED:
    Fire expansion board OLED socket: 3V3, GND, PB6 (SCL), PB7 (SDA).
    Software I2C, SSD1306 address 0x78.

Notes:
    PA9/PA10/PA11 are used by X6/X7/X8 (keep USE_SERIAL 0 and remove J5
    CH340 jumpers 7-8 / 9-10). PB13/PB14 are also on the U6 TB6612 socket;
    do not plug the onboard TB6612 module.

Heartbeat: PA1 red LED.
Button: PB15 onboard, active high.
**************************************************************************/

#define USE_SERIAL       0      /* OLED is the debug display; PA9/PA10 stay unused */
#define USE_SERIAL_CMD   0      /* 1 = enable v/k/t/p/i/s/r serial commands */
#define PWM_MAX          7000

/* TIM4 samples the digital probes. TIM1 owns all steering and speed state. */
#define CTRL_PERIOD_MS   LINE_PERIOD_MS
#define LINE_TIM_PSC     719  /* 72MHz / 720 = 100kHz */

#define CTRL_SCALE_PCT   80
#define TURN_SCALE_PCT   80
#define DEFAULT_BASE     ((10 * CTRL_SCALE_PCT) / 100)
#define DEFAULT_LINE_KP  ((20 * TURN_SCALE_PCT) / 100)
#define DEFAULT_TURN_SCALE 10
#define DEFAULT_SPEED_KP 24.0f
#define DEFAULT_SPEED_KI 5.0f
#define LEFT_RIGHT_SWAP  0
#define LINE_REVERSE     1
#define BUTTON_ACTIVE_LOW 0
#define ENC_A_DEBUG      0

/* ---- wheel balance ----------------------------------------------------
   The speed loop drives each wheel to the same count per tick, so what
   it really equalises is "counts", not "revolutions per second". Encoder
   A is a software 4x quadrature decoder on PB3/PB4, encoder B is TIM3 in
   encoder mode; if one side really produces twice the pulses for the
   same rotation (or the two gearboxes differ by a few percent), the car
   will pull to one side even though the OLED shows A == B.
   These per-mille scales correct the *measurement*. 1000 = no change.
   How to calibrate: push the car straight by hand for about a metre
   with the motors stopped - line 4 then shows the SA/SB totals - and
   set SPD_SCALE_A = 1000 * SB / SA (round to the nearest 5). */
#define SPD_SCALE_A      1000
#define SPD_SCALE_B      1000

/* Set to 1 for a bench motor test: ignores the line sensor and drives
   both wheels forward at DEFAULT_BASE. It starts automatically at
   power-on; press PB15 to stop, press again to run again.
   Set back to 0 for normal line following. */
#define MOTOR_TEST       0


#if USE_SERIAL
#include <stdio.h>
#include "usart.h"
#define LOG(...) printf(__VA_ARGS__)
#else
#define LOG(...) do {} while (0)
#endif

#include "delay.h"
#include "gpio.h"
#include "moto.h"
#include "pwm.h"
#include "encoder.h"
#include "pid.h"
#include "OLED.h"

#include "line_follow.h"

SpeedPID pidA;
SpeedPID pidB;

volatile int g_base = 0;
volatile int g_line_kp = DEFAULT_LINE_KP;
volatile int g_turn_scale = DEFAULT_TURN_SCALE;

volatile u8  g_line = LINE_ALL_WHITE;
volatile int g_error = 0;
volatile int g_speed = 0;
volatile int g_turn100 = 100;
volatile int g_lost = 0;
static volatile LineState g_line_state = LINE_IDLE;
static volatile u16 g_lost_ms = 0;

volatile int g_encA = 0;
volatile int g_encB = 0;
volatile u32 g_encA_total = 0;
volatile u32 g_encB_total = 0;
volatile int g_outA = 0;
volatile int g_outB = 0;
static volatile u8 g_running = 0;

/* "Arrived" indicator latch: set once LINE_FINISHED is reached, cleared by
   SetRunSpeed(). Purely an output flag; it never feeds back into control. */
static volatile u8 g_done_latched = 0;
static u8 g_done_logged = 0;
static u8 g_done_div = 0;

static LineSampler line_sampler;
static LineFollow line_follow;

static void OLED_ShowLineBits(u8 bits)
{
    u8 i;

    /* Show 8 probes from physical left (bit0) to right (bit7) in cols 3..10. */
    for (i = 0; i < LINE_SENSOR_COUNT; i++)
    {
        OLED_ShowChar(1, (uint8_t)(3 + i), (char)('0' + ((bits >> i) & 1)));
    }
}

static u8 Reverse8(u8 s)
{
    return (u8)(((s & 0x01) << 7) |
                ((s & 0x02) << 5) |
                ((s & 0x04) << 3) |
                ((s & 0x08) << 1) |
                ((s & 0x10) >> 1) |
                ((s & 0x20) >> 3) |
                ((s & 0x40) >> 5) |
                ((s & 0x80) >> 7));
}

static void Heartbeat_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_SetBits(GPIOA, GPIO_Pin_1);
}

static void Led_Done_Set(uint8_t on)
{
    if (on) GPIO_ResetBits(GPIOA, GPIO_Pin_15);
    else    GPIO_SetBits(GPIOA, GPIO_Pin_15);
}

/* PA15 "arrived" light for problem 1, driving an external LED.
   Active low: low = lit, high = off.
   PA15 is JTDI; encoder.c already runs GPIO_Remap_SWJ_JTAGDisable (SWD kept)
   before this init, so PA15 is a plain GPIO here. TIM2 uses partial remap 2,
   so PA15 is not a TIM2 pin either.
   Not hooked into the control flow yet; see the TODO in the TIM1 ISR. */
static void Led_Done_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    Led_Done_Set(0);
}

/* Control timer. TIM2 is PWM, TIM3 is encoder B, so use TIM1. */
static void Timer1_Init(u16 arr, u16 psc)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    TIM_TimeBaseStructure.TIM_Period = arr;
    TIM_TimeBaseStructure.TIM_Prescaler = psc;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);

    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM1, ENABLE);
}

/* TIM4 continuously accumulates 10kHz probe samples across the full 5ms tick. */
static void Timer4_Init(u16 arr, u16 psc)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    TIM_TimeBaseStructure.TIM_Period = arr;
    TIM_TimeBaseStructure.TIM_Prescaler = psc;
    TIM_TimeBaseStructure.TIM_ClockDivision = 0;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM4, &TIM_TimeBaseStructure);

    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = TIM4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    TIM_Cmd(TIM4, ENABLE);
}

void TIM4_IRQHandler(void)
{
    u8 raw;

    if (TIM_GetITStatus(TIM4, TIM_IT_Update) == RESET) return;
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    raw = Sensor_Read();
    if (LINE_REVERSE) raw = Reverse8(raw);
    g_line = raw;
    LineSampler_Sample(&line_sampler, raw);
}

/* One 5ms tick atomically consumes the full 5ms (50-sample) vote window,
   computes both wheel targets, then runs both speed PI loops. */
void TIM1_UP_IRQHandler(void)
{
    LineTargets target = {0, 0};
    uint64_t votes;
    uint32_t irq_mask;
    int sum;

    if (TIM_GetITStatus(TIM1, TIM_IT_Update) == RESET) return;
    TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

    irq_mask = __get_PRIMASK();
    __disable_irq();
    votes = LineSampler_Take(&line_sampler);
    __set_PRIMASK(irq_mask);

    g_encA = Encoder_Read_A_SW() * SPD_SCALE_A / 1000;
    g_encB = Encoder_Read_TIM3() * SPD_SCALE_B / 1000;
    g_encA_total += (u32)abs(g_encA);
    g_encB_total += (u32)abs(g_encB);

#if MOTOR_TEST
    target.left_q8 = target.right_q8 = g_base * LINE_SPEED_UNIT;
#else
    if (g_base > 0)
    {
        LineState previous_state = line_follow.state;
#if LEFT_RIGHT_SWAP
        LineFollow_FeedOdometry(&line_follow, g_encB, g_encA);
#else
        LineFollow_FeedOdometry(&line_follow, g_encA, g_encB);
#endif
        target = LineFollow_Update(&line_follow, votes, g_base,
                                   g_line_kp * g_turn_scale / 10,
                                   (g_encA + g_encB) / 2);
        if (line_follow.state != previous_state &&
            (line_follow.state == LINE_BAR_ALIGN || line_follow.state == LINE_BAR_STRAIGHT))
        {
            SpeedPID_Reset(&pidA);
            SpeedPID_Reset(&pidB);
        }
        /* "Arrived" indicator: PA15 low lights the external LED (LED between VCC
           and PA15). Latch it here; SetRunSpeed() clears it on the next start. */
        if (line_follow.state != previous_state && line_follow.state == LINE_FINISHED)
        {
            g_done_latched = 1;
            Led_Done_Set(1);
        }
        g_line_state = line_follow.state;
        g_lost_ms = (u16)(line_follow.lost_ticks * CTRL_PERIOD_MS);
        g_lost = line_follow.lost_ticks != 0;
        g_error = line_follow.position / 10;
        if (line_follow.state == LINE_LOST || line_follow.state == LINE_FINISHED)
        {
            g_base = 0;
            g_running = 0;
        }
    }
#endif

    sum = target.left_q8 + target.right_q8;
    g_speed = (sum + LINE_SPEED_UNIT) / (2 * LINE_SPEED_UNIT);
    g_turn100 = sum ? 100 * (2 * target.right_q8) / sum : 100;
#if LEFT_RIGHT_SWAP
    pidA.target = (float)target.right_q8 / LINE_SPEED_UNIT;
    pidB.target = (float)target.left_q8 / LINE_SPEED_UNIT;
#else
    pidA.target = (float)target.left_q8 / LINE_SPEED_UNIT;
    pidB.target = (float)target.right_q8 / LINE_SPEED_UNIT;
#endif

    g_outA = SpeedPID_Update(&pidA, g_encA);
    g_outB = SpeedPID_Update(&pidB, g_encB);
    if (target.left_q8 != 0 || target.right_q8 != 0)
    {
        Motor_Set(MOTOR_A, g_outA);
        Motor_Set(MOTOR_B, g_outB);
    }
    else
        Motor_Stop();
}

static void SetRunSpeed(int base)
{
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();

    LineSampler_Reset(&line_sampler);
    LineFollow_Reset(&line_follow);
    g_line_state = LINE_IDLE;
    g_lost_ms = 0;
    g_lost = 0;
    g_error = 0;
    g_speed = 0;
    g_turn100 = 100;
    g_outA = 0;
    g_outB = 0;
    g_encA_total = 0;
    g_encB_total = 0;
    SpeedPID_Reset(&pidA);
    SpeedPID_Reset(&pidB);
    if (base > 0) TIM3->CNT = 0;
    else Motor_Stop();
    g_base = base;
    g_running = (u8)(base > 0);
    g_done_latched = 0;
    g_done_logged = 0;
    Led_Done_Set(0);   /* standby / not arrived: PA15 high, LED off */

    __set_PRIMASK(irq_mask);
}

static void ToggleRun(void)
{
    if (g_running)
    {
        SetRunSpeed(0);
        LOG("STOP\r\n");
    }
    else
    {
        SetRunSpeed(DEFAULT_BASE);
        LOG("RUN base=%d\r\n", DEFAULT_BASE);
    }
}

static u8 Button_Scan(void)
{
    static u8 last = 1;
    static u8 count = 0;
    u8 now = Button_Read();
    u8 pressed_level = (BUTTON_ACTIVE_LOW ? 0 : 1);

    if (now != last)
    {
        if (++count >= 3)
        {
            last = now;
            count = 0;
            if (now == pressed_level) return 1;
        }
    }
    else
    {
        count = 0;
    }

    return 0;
}

#if USE_SERIAL_CMD
static void ShowHelp(void)
{
    LOG("\r\nCommands (send with CR/LF):\r\n");
    LOG("  v8   base speed = 8 counts/5ms\r\n");
    LOG("  k18  line gain = 18 percent of base per probe spacing\r\n");
    LOG("  t10  turn scale = 10 (10 = 1.0x)\r\n");
    LOG("  p10  speed Kp = 10\r\n");
    LOG("  i1   speed Ki = 1\r\n");
    LOG("  s    stop\r\n");
    LOG("  r    reset\r\n");
    LOG("  ?    help\r\n");
}

static void HandleCommand(void)
{
    int len;
    char cmd;
    float value;

    len = USART_RX_STA & 0x3FFF;
    USART_RX_BUF[len] = '\0';

    cmd = (char)USART_RX_BUF[0];
    value = atof((char *)&USART_RX_BUF[1]);

    switch (cmd)
    {
        case 'v': case 'V':
        {
            int base = value > LINE_MAX_BASE_COUNTS ? LINE_MAX_BASE_COUNTS :
                       value > 0 ? (int)value : 0;
            if (!base || !g_running) SetRunSpeed(base);
            else g_base = base;
            LOG("base = %d\r\n", g_base);
            break;
        }
        case 'k': case 'K':
            g_line_kp = value > LINE_MAX_GAIN ? LINE_MAX_GAIN : value > 0 ? (int)value : 0;
            LOG("line Kp = %d\r\n", g_line_kp); break;
        case 't': case 'T':
            g_turn_scale = value > 20 ? 20 : value > 0 ? (int)value : 0;
            LOG("turn scale = %d\r\n", g_turn_scale); break;
        case 'p': case 'P':
            pidA.kp = pidB.kp = value;
            LOG("speed Kp = %d\r\n", (int)value); break;
        case 'i': case 'I':
            pidA.ki = pidB.ki = value;
            LOG("speed Ki = %d.%02d\r\n", (int)value, (int)(value * 100) % 100); break;
        case 's': case 'S':
            SetRunSpeed(0);
            LOG("STOP\r\n"); break;
        case 'r': case 'R':
            SetRunSpeed(0);
            TIM3->CNT = 0;
            LOG("RESET\r\n"); break;
        case '?': ShowHelp(); break;
        default: ShowHelp(); break;
    }

    USART_RX_STA = 0;
}
#endif

int main(void)
{
    u16 led_div = 0;
    u16 oled_div = 0;
#if USE_SERIAL
    u16 dbg_div = 0;
#endif

    SystemInit();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    delay_init();

    Gpio_Init();
    Sensor_Init();
    Button_Init();
    pwm_init(7199, 0);
    Motor_Stop();

    Encoder_Init_A_SW();
    Encoder_Init_TIM3();

    SpeedPID_Init(&pidA, DEFAULT_SPEED_KP, DEFAULT_SPEED_KI, PWM_MAX);
    SpeedPID_Init(&pidB, DEFAULT_SPEED_KP, DEFAULT_SPEED_KI, PWM_MAX);

#if MOTOR_TEST
    /* Bench test starts automatically. PB15 still stops/restarts it. */
    g_running = 1;
    g_base = DEFAULT_BASE;
#endif

    Heartbeat_Init();
    Led_Done_Init();
#if USE_SERIAL
    uart_init(115200);
#endif

    OLED_Init();
    OLED_Clear();

    Timer1_Init((u16)(CTRL_PERIOD_MS * 10 - 1), 7199);
    Timer4_Init((u16)(100000 / LINE_SAMPLE_HZ - 1), LINE_TIM_PSC);

    LOG("\r\nFire expansion line-follow\r\n");
    LOG("Motor: PB10/PB11/PA4/PA5/PB8/PB9\r\n");
    LOG("Line: PB5/PB12/PA8/PB13/PB14/PA9/PA10/PA11\r\n");
    LOG("Debug UART: USART1 PA9/PA10, 115200\r\n");
    LOG("Encoder A: PB3/PB4, encoder B: PA6/PA7\r\n");
    LOG("Button: onboard PB15, active high\r\n");
#if USE_SERIAL_CMD
    ShowHelp();
#endif

    while (1)
    {
        if (Button_Scan())
        {
            ToggleRun();
        }

#if USE_SERIAL_CMD
        if (USART_RX_STA & 0x8000)
        {
            HandleCommand();
        }
#endif

#if USE_SERIAL
        /* Print the 8 line-sensor bits and PID state every 100ms.
           b0..b7 correspond to left..right (X1..X8); white = 1, black = 0. */
        if (++dbg_div >= 5)
        {
            u8 line_now = g_line;

            dbg_div = 0;
            printf("line=0x%02X %d%d%d%d%d%d%d%d run=%d base=%d lost=%d err=%d spd=%d turn=%d encA=%d encB=%d outA=%d outB=%d\r\n",
                   line_now,
                   (line_now >> 0) & 1,
                   (line_now >> 1) & 1,
                   (line_now >> 2) & 1,
                   (line_now >> 3) & 1,
                   (line_now >> 4) & 1,
                   (line_now >> 5) & 1,
                   (line_now >> 6) & 1,
                   (line_now >> 7) & 1,
                   g_running, g_base, g_lost, g_error, g_speed, g_turn100,
                   g_encA, g_encB, g_outA, g_outB);
        }
#endif

        /* OLED debug page, refresh slower than the serial output.
           Line1: L:<8 bits> <state><lost_ms>, Line2: error/turn,
           Line3: encoders, Line4: PID output A/B (or SA/SB when stopped). */
        if (++oled_div >= 10)
        {
            oled_div = 0;

            OLED_ShowString(1, 1, "L:");
            OLED_ShowLineBits(g_line);
            OLED_ShowChar(1, 11, ' ');
            OLED_ShowChar(1, 12, "-FGSXARD"[g_line_state]);
            OLED_ShowNum(1, 13, g_lost_ms, 4);

#if ENC_A_DEBUG
            /* Temporary page: A/B speeds, raw PB3/PB4, per-channel edges. */
            OLED_ShowString(2, 1, "A:");
            OLED_ShowSignedNum(2, 3, g_encA, 3);
            OLED_ShowString(2, 8, "B:");
            OLED_ShowSignedNum(2, 10, g_encB, 3);

            {
                u8 raw = Encoder_Get_A_Raw();
                OLED_ShowString(3, 1, "0:");
                OLED_ShowNum(3, 3, raw & 0x01, 1);
                OLED_ShowString(3, 5, "1:");
                OLED_ShowNum(3, 7, (raw >> 1) & 0x01, 1);
            }

            OLED_ShowString(4, 1, "E0:");
            OLED_ShowNum(4, 4, Encoder_Get_A_E0() % 1000, 3);
            OLED_ShowString(4, 8, "E1:");
            OLED_ShowNum(4, 11, Encoder_Get_A_E1() % 1000, 3);
#else
            OLED_ShowString(2, 1, "E:");
            OLED_ShowSignedNum(2, 4, g_error, 2);
            OLED_ShowString(2, 8, "T:");
            OLED_ShowNum(2, 11, (uint32_t)g_turn100, 3);

            OLED_ShowString(3, 1, "A:");
            OLED_ShowSignedNum(3, 4, g_encA, 3);
            OLED_ShowString(3, 9, "B:");
            OLED_ShowSignedNum(3, 12, g_encB, 3);

            /* Line 4: PID output while running; while stopped it shows
               the cumulative counts, so pushing the car straight by hand
               tells you whether the two encoders agree (SA vs SB). */
            if (g_running)
            {
                OLED_ShowString(4, 1, "OA:");
                OLED_ShowSignedNum(4, 4, g_outA, 4);
                OLED_ShowString(4, 10, "B:");
                OLED_ShowSignedNum(4, 12, g_outB, 4);
            }
            else
            {
                OLED_ShowString(4, 1, "SA:");
                OLED_ShowNum(4, 4, g_encA_total % 10000, 4);
                OLED_ShowString(4, 9, "SB:");
                OLED_ShowNum(4, 12, g_encB_total % 10000, 4);
            }
#endif
        }

        /* Arrived indicator: PA15 blinks at ~2 Hz once LINE_FINISHED is reached.
           Standby is high (LED off); SetRunSpeed() clears the latch. */
        if (g_done_latched)
        {
            if (++g_done_div >= 25)
            {
                g_done_div = 0;
                GPIO_WriteBit(GPIOA, GPIO_Pin_15,
                              (BitAction)(1 - GPIO_ReadOutputDataBit(GPIOA, GPIO_Pin_15)));
            }
            if (!g_done_logged)
            {
                g_done_logged = 1;
                LOG("ARRIVED: PA15 blinking\r\n");
            }
        }

        if (g_running)
        {
            if (++led_div >= 10)
            {
                led_div = 0;
                GPIO_WriteBit(GPIOA, GPIO_Pin_1,
                              (BitAction)(1 - GPIO_ReadOutputDataBit(GPIOA, GPIO_Pin_1)));
            }
        }
        else
        {
            if (++led_div >= 50)
            {
                led_div = 0;
                GPIO_WriteBit(GPIOA, GPIO_Pin_1,
                              (BitAction)(1 - GPIO_ReadOutputDataBit(GPIOA, GPIO_Pin_1)));
            }
        }

        delay_ms(10);
    }
}
