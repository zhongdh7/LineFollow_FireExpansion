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

Line sensor:
    OUT1 PB5, OUT2 PB12, OUT3 PA8, OUT4 PB13, OUT5 PB14

OLED:
    Fire expansion board OLED socket: 3V3, GND, PB6 (SCL), PB7 (SDA).
    Software I2C, SSD1306 address 0x78.

Reserved:
    OpenMV uses PA11/PA12 (reserved, no code yet).
    PB13/PB14 are also on the U6 TB6612 socket; do not plug the onboard
    TB6612 module when PB13/PB14 are used for the line sensor.

Heartbeat: PA1 red LED.
Button: PB15 onboard, active high.
**************************************************************************/

#define USE_SERIAL       0      /* OLED is the debug display; PA9/PA10 stay unused */
#define USE_SERIAL_CMD   0      /* 1 = enable v/k/t/p/i/s/r serial commands */
#define PWM_MAX          7000

/* ---- control tick ----------------------------------------------------
   TIM1 runs at 72MHz / (7199+1) = 10kHz, so one control period is
   CTRL_PERIOD_MS * 10 counts. It used to be 10ms (100Hz); 5ms (200Hz)
   halves the delay between "the probes see the line move" and "the wheel
   targets change", which is where a tight bend is lost.
   Everything below is per control tick, so halving the period halves the
   count values - the whole set moves together:
       DEFAULT_BASE 20 -> 10,  SPEED_KFF 180 -> 360
       SPEED_KP 12 -> 24 (the error step is halved, so the gain doubles)
       SPEED_KI 5 stays (half the error, twice as often = same integral)
       LINE_SPEED_DROP 2 -> 1 -> 0 (it is in counts)
   Time constants are written in ms and converted with CTRL_TICKS(), so
   they keep their real meaning if the period changes again.
   The speed and steering amounts are also wrapped in SCALE(), so
   CTRL_SCALE_PCT below lowers them all together. */
#define CTRL_PERIOD_MS   5
#define CTRL_TICKS(ms)   ((ms) / CTRL_PERIOD_MS)

/* ---- one knob for "how fast / how hard it turns" ---------------------
   Every speed and steering parameter below is written as its nominal
   value wrapped in SCALE(), so this single percentage lowers the whole
   set together and keeps their ratio (a slower car still turns with the
   same authority relative to its speed):
       100 = nominal, 80 = 20% slower and 20% gentler steering.
   The nominal numbers are what the previous versions were tuned to; the
   comment next to each one says what the value means at 100%. */
#define CTRL_SCALE_PCT   80
#define SCALE(v)         (((v) * CTRL_SCALE_PCT) / 100)

/* ---- steering rate, on its own knob --------------------------------
   CTRL_SCALE_PCT already scales the steering together with the speed.
   TURN_SCALE_PCT trims the steering *rate* further without touching the
   straight-line speed: it is applied on top of SCALE(), so the turn gain
   is SCALE(50) * TURN_SCALE_PCT / 100.
       100 = keep SCALE(50) = 40, 80 = 80% of that = 32 (in use),
       20 = one fifth of that = 8.
   Put it back to 100 to get the full scaled steering back. */
#define TURN_SCALE_PCT   80
#define TURN_SCALE(v)    (((v) * TURN_SCALE_PCT) / 100)

/* ---- line sampling tick ----------------------------------------------
   The 5 probes are only 5 digital inputs, so they are read on their own
   fast timer (TIM4) instead of once per control period. The chain is
   72MHz / (719+1) = 100kHz, then / (9+1) = 10kHz: one sample every 100us,
   which is about as fast as the TCRT5000 comparator can follow and about
   as fast as this interrupt can run before it starts eating the main loop.
   The whole steering decision (error -> speed/turn) runs inside it, so a
   bend is noticed within 100us.
   TIM1 still applies the targets to the speed PI every 5ms, because the
   encoder needs a few counts per tick to measure speed with usable
   resolution - that, not this sampling rate, is the real ceiling on how
   fast the wheels can react. */
#define LINE_TICK_HZ     10000                        /* line samples per second */
#define LINE_TICKS(ms)   ((ms) * (LINE_TICK_HZ / 1000))/* 10 ticks per ms */
#define LINE_TIM_PSC     719                          /* 72MHz / 720 = 100kHz */

#define DEFAULT_SPEED_KP 24.0f
#define DEFAULT_SPEED_KI 5.0f
#define LEFT_RIGHT_SWAP  0       /* 0: A gets the left target, B gets the right target */
#define START_STRAIGHT_TICKS CTRL_TICKS(300)  /* 300ms straight assist after start */
#define ENC_A_DEBUG      0       /* 1 = temporary encoder A debug page; 0 = normal E/T/OA/OB page */
#define DEFAULT_BASE     SCALE(10)   /* 10 counts/tick at 100% = straight speed */
/* Steering authority.
   The line error is measured in "sensor slots": -2 = line two slots to the
   left of centre, +2 = two slots to the right, and half slots in between.
   turn100 is the right-wheel share (200 - turn100 = left wheel share), so
   turn100 > 100 turns left and < 100 turns right.
   DEFAULT_LINE_KP is how much turn100 moves per slot of error: 50 at full
   scale means a full two-slot error asks for turn100 = 0 / 200, i.e. the
   inner wheel stops and the outer one runs at 2x - a pivot on the spot.
   What is actually used is TURN_SCALE(SCALE(50)): 50 * 80% * 80% = 32, so
   a full two-slot error asks for turn100 = 36 / 164, i.e. the outer wheel
   runs about 4.5x the inner one instead of a full pivot.
   LINE_SPEED_DROP is how much of the mean speed is given up per slot of
   error. It is 0: turning needs wheel speed DIFFERENCE, not less speed,
   and slowing down first made the car run wide in every bend. Set it to
   1-2 only if the car is too fast for the track. */
#define DEFAULT_LINE_KP  TURN_SCALE(SCALE(50))  /* 50 nominal -> 40 -> 32 */
#define LINE_TURN_MIN    0       /* clamp on turn100 (right-wheel share) */
#define LINE_TURN_MAX    200
/* Soft knee on the steering input. Full gain up to one probe slot of
   error, half gain beyond it: the two outer sensors detecting the line
   used to swing the wheels all the way (turn100 36 / 164), which throws
   the nose around. With the knee they stop at 52 / 148 while small
   errors keep exactly the same response. kp is untouched. */
#define LINE_KNEE_ERR    10      /* one slot, in tenths of a slot */
#define LINE_KNEE_DIV    2       /* slope beyond the knee: /2 = half gain */
/* Chopped steering: instead of holding the computed turn forever, the
   car turns for LINE_PULSE_TURN_MS and then runs straight for
   LINE_PULSE_STRAIGHT_MS, repeating. Average correction is the duty
   cycle, so the defaults (80 / 40) turn about two thirds as hard but in
   distinct bursts, which stops one long correction from dragging the
   nose across the track. Bypassed entirely while an outer probe sees
   the line. Set LINE_PULSE_STRAIGHT_MS to 0 for continuous steering. */
#define LINE_PULSE_TURN_MS      80
#define LINE_PULSE_STRAIGHT_MS  40
#define LINE_SPEED_DROP  0
#define DEFAULT_TURN_SCALE 10
#define LINE_LOST_STOP   LINE_TICKS(1200)  /* 1200ms */
/* Route memory (remember the path, go back to it after losing the line).
   While the line is visible the car keeps the last 480ms of (distance,
   sideways error). When the line disappears the stored trend says where
   the route went, and the lost branch steers along that memory instead
   of just coasting straight. See Path_* below.
      PATH_LEN      samples kept (96 * 5ms = 480ms of route, ~7cm at the
                    current speed - long enough to hold a whole bend)
      PATH_MIN_DS   minimum odometer span for a usable slope (counts) */
#define PATH_LEN          96
#define PATH_MIN_DS       6
/* The return-to-route slope is measured across the whole memory, so the
   chord is long and its direction is the bend's, not one sample's noise.
   The anticipation slope uses only the recent tail: a long window would
   average away a tight corner and steer late. */
#define PATH_SLOPE_PTS    PATH_LEN   /* 480ms: used when the line is lost */
#define PATH_TREND_PTS    48         /* 240ms: used while following it */
/* Anticipation from the remembered route. Every steering command adds the
   drift of the recent route, evaluated LINE_TREND_LOOKAHEAD counts
   ahead of the nose: the car starts correcting a bend before the error has
   built up, instead of after. 0 in LINE_TREND_LOOKAHEAD disables it. */
#define LINE_TREND_LOOKAHEAD  32   /* odometer counts (~20ms of travel) */
#define LINE_TREND_MAX    10       /* clamp, tenths of a probe slot */
/* Line-lost memory steering:
     LINE_MEM_TICKS    how long it is allowed to run (after the coast)
     LINE_MEM_SPEED    mean speed while following the memory, counts/tick
     LINE_MEM_KP       how hard it turns back onto the remembered route
     LINE_MEM_MAX_ERR  clamp on the predicted error, tenths of a slot */
#define LINE_MEM_SPEED    SCALE(8)    /* 8 at 100% */
#define LINE_MEM_KP       SCALE(30)   /* 30 at 100% */
#define LINE_MEM_MAX_ERR  30
/* Line-lost coasting. The 5-way TCRT5000 is mounted with gaps between
   the probes, so the line really does sit "between" two sensors for a
   few samples, and a fast bend can also blank all five briefly. If the
   motor command is zeroed on the first blank sample the car stutters:
   stop for one tick, then the feed-forward yanks it back. Keep the last
   valid speed/turn for LINE_HOLD_TICKS so the car coasts on its own
   forward momentum, then hands over to the remembered route for
   LINE_MEM_RUN_MS, and stops after LINE_LOST_STOP.
   Raise LINE_HOLD_TICKS for a faster/heavier car, lower it if the car
   over-runs tight turns. */
#define LINE_HOLD_TICKS  LINE_TICKS(500)   /* 500ms full-speed coast */
#define LINE_MEM_RUN_MS  600               /* how long the memory steers, ms */
#define LINE_MEM_TICKS   (LINE_HOLD_TICKS + LINE_TICKS(LINE_MEM_RUN_MS))
#define LINE_REVERSE     0
#define BUTTON_ACTIVE_LOW 0      /* onboard PB15 is active high */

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

/* The old 9-entry pattern table was removed. It gave 4-of-5 black patterns
   a weak turn (turn100 80..120) and, for several of them, a turn direction
   opposite to what the same pattern means to the weighted formula below.
   Every pattern now goes through the formula, so the steering is
   proportional and consistent from one probe slot of error to two. */

SpeedPID pidA;
SpeedPID pidB;

volatile int g_base = 0;
volatile int g_line_kp = DEFAULT_LINE_KP;
volatile int g_turn_scale = DEFAULT_TURN_SCALE;

volatile u8  g_line = 0;
volatile int g_error = 0;
volatile int g_speed = 0;
volatile int g_turn100 = 100;
volatile int g_lost = 0;
volatile u16 g_lost_count = 0;

volatile int g_encA = 0;
volatile int g_encB = 0;
volatile u32 g_encA_total = 0;
volatile u32 g_encB_total = 0;
volatile int g_outA = 0;
volatile int g_outB = 0;
volatile u16 g_start_ticks = START_STRAIGHT_TICKS;

static float g_speed_kp = DEFAULT_SPEED_KP;
static float g_speed_ki = DEFAULT_SPEED_KI;
static int g_last_line_error = 0;
static volatile int g_last_speed = 0;      /* last speed with the line seen */
static volatile int g_last_turn100 = 100;  /* last turn ratio with the line seen */
static u8 g_running = 0;

/* Route memory: while the line is visible the car stores the pair
   (own travelled distance, sideways error), i.e. a short piece of the
   line it just followed. After the line disappears, the trend of that
   piece says where the route went, so the car can steer back onto it
   instead of coasting off into the outside of the turn. */
static volatile s32 g_path_S = 0;    /* odometer, counts (both wheels) */
static s32  path_S[PATH_LEN];
static s16  path_e[PATH_LEN];
static u8   path_i = 0;
static u8   path_n = 0;
static int  g_line_error10 = 0;      /* error10 of the latest good sample */
static s16  g_mem_e_last = 0;        /* error10 when the line was lost */
static s16  g_mem_slope = 0;         /* error10 per count, Q8, long window */
static s16  g_trend_slope = 0;       /* error10 per count, Q8, short window */
static s32  g_mem_S_lost = 0;        /* odometer when the line was lost */
static volatile u8 g_lost_mem = 0;   /* 1 = steering from the memory */
static volatile u16 g_pulse_phase = 0;  /* chopped-steering phase counter */

static void OLED_ShowLineBits(u8 bits)
{
    u8 i;

    /* Show OUT1..OUT5 from left to right (bit0 first), matching the
       serial output's b0..b4 order. */
    for (i = 0; i < 5; i++)
    {
        OLED_ShowChar(1, 7 + i, (char)('0' + ((bits >> i) & 1)));
    }
}

static u8 Reverse5(u8 s)
{
    return (u8)(((s & 0x01) << 4) |
                ((s & 0x02) << 2) |
                (s & 0x04) |
                ((s & 0x08) >> 2) |
                ((s & 0x10) >> 4));
}

/* ---------------------------------------------------------------------
   Route memory ("remember the path, go back to it after losing the line")
   ---------------------------------------------------------------------
   The five probes only say "the line is one of five places right now";
   once all five are white there is nothing to steer by. What we do have
   is where the line was a moment ago, in the car's own frame:

       S      distance driven  (average of the two encoders, counts)
       e      sideways error   (error10, tenths of a probe slot)

   Storing (S, e) every 5ms gives a short piece of the route. Between
   the oldest and newest sample, de/dS is the tangent of the angle
   between the car's heading and the line, so extrapolating past the
   last sample while keeping that tangent reconstructs where the route
   continues. Steering by that point is what "return to the route"
   means for a car that can only see 5 binary sensors.

   Everything is integer: S in counts, e in tenths, the slope in Q8.
   ------------------------------------------------------------------- */

/* Tangent of the remembered route: de/dS in Q8, over the last `pts`
   samples of the ring buffer. Refreshed on every sample (5ms), so each
   new steering command looks at the route of the last 480ms; Path_Latch
   only has to freeze the point where the line disappeared. */
static s16 Path_Slope_Over(u8 pts)
{
    u8  oldest;
    u8  newest;
    s32 dS;

    if (path_n < PATH_MIN_DS)
    {
        return 0;
    }

    if (pts > path_n)
    {
        pts = (u8)path_n;
    }

    oldest = (u8)((path_i + PATH_LEN - pts) % PATH_LEN);
    newest = (u8)((path_i + PATH_LEN - 1) % PATH_LEN);
    dS = path_S[newest] - path_S[oldest];
    if (dS < PATH_MIN_DS)
    {
        return 0;
    }

    return (s16)(((s32)(path_e[newest] - path_e[oldest]) * 256) / dS);
}

static void Path_Reset(void)
{
    path_i = 0;
    path_n = 0;
    g_line_error10 = 0;
    g_mem_e_last = 0;
    g_mem_slope = 0;
    g_trend_slope = 0;
    g_mem_S_lost = 0;
    g_lost_mem = 0;
}

/* Called from the 5ms loop while the line is visible. */
static void Path_Record(void)
{
    path_S[path_i] = g_path_S;
    path_e[path_i] = (s16)g_line_error10;
    path_i = (u8)((path_i + 1) % PATH_LEN);
    if (path_n < PATH_LEN)
    {
        path_n++;
    }

    /* Refresh both slopes before the next command is issued: the long one
       is what the lost branch extrapolates, the short one is the trend the
       normal steering anticipates with. */
    g_mem_slope = Path_Slope_Over(PATH_SLOPE_PTS);
    g_trend_slope = Path_Slope_Over(PATH_TREND_PTS);
}

/* Called on the first blank sample: freeze the trend of the route.
   The buffer is filled by the (higher priority) TIM1 handler, so the
   interrupt is masked for the few reads it takes to copy the ends out. */
static void Path_Latch(void)
{
    /* The slope is already refreshed by Path_Record every 5ms; freezing
       it again here from a half-updated buffer would only add jitter.
       Mask TIM1 so e_last / S_lost are taken from one clean 5ms tick. */
    TIM_ITConfig(TIM1, TIM_IT_Update, DISABLE);

    g_mem_e_last = (s16)g_line_error10;
    g_mem_S_lost = g_path_S;

    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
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

/* TIM4: the 100us line-sampling tick (10kHz). Lower preemption priority
   than TIM1, so it can never delay the speed loop; TIM1 can interrupt it,
   which is harmless because the two only meet through g_speed / g_turn100. */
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

static void Line_Control(u8 raw, int *speed, int *turn100, int *err_out, u8 *lost)
{
    u8 s = raw;
    u8 black;
    int i;
    int sum = 0;
    int count = 0;
    int error;
    int error10;
    int steer10;
    int trend10;

    if (LINE_REVERSE)
    {
        s = Reverse5(s);
    }

    black = (u8)((~s) & 0x1F);
    for (i = 0; i < 5; i++)
    {
        if (black & (1 << i))
        {
            sum += (i - 2);
            count++;
        }
    }

    if (count == 0)
    {
        *lost = 1;
        *err_out = g_last_line_error;

        /* First blank sample: freeze the route trend before the car has
           moved away from the point where the line disappeared. */
        if (g_lost_count == 0)
        {
            Path_Latch();
            g_lost_mem = 1;
        }

        /* Coast for LINE_HOLD_TICKS, then follow the remembered route
           back, then give up and stop. */
        if (g_lost_count < LINE_HOLD_TICKS)
        {
            *speed = g_last_speed;
            *turn100 = g_last_turn100;
        }
        else if (g_lost_mem && g_lost_count < LINE_MEM_TICKS)
        {
            /* Where the route should be now: last known error plus the
               remembered drift over the distance driven since the loss. */
            int pred = (int)g_mem_e_last +
                       (int)(((s32)g_mem_slope * (g_path_S - g_mem_S_lost)) >> 8);

            if (pred > LINE_MEM_MAX_ERR)  pred = LINE_MEM_MAX_ERR;
            if (pred < -LINE_MEM_MAX_ERR) pred = -LINE_MEM_MAX_ERR;

            *speed = LINE_MEM_SPEED;
            *turn100 = 100 - (LINE_MEM_KP * pred) / 10;
            if (*turn100 < LINE_TURN_MIN) *turn100 = LINE_TURN_MIN;
            if (*turn100 > LINE_TURN_MAX) *turn100 = LINE_TURN_MAX;
        }
        else
        {
            /* The route memory says the line should be here and it is
               not: stop instead of driving blind. */
            *speed = 0;
            *turn100 = 100;
        }
        return;
    }

    *lost = 0;
    /* Keep one decimal of resolution. Two adjacent sensors straddling the
       line used to collapse to error 0 ("dead centre"), so the car got no
       correction for half a slot of drift. */
    error10 = (sum * 10) / count;
    error = error10 / 10;
    *err_out = error;
    g_line_error10 = error10;   /* route memory stores the fine value */

    /* Steering: the mean speed is g_base (LINE_SPEED_DROP = 0), and the
       whole correction is in the wheel differential. Two probe slots of
       error swing turn100 from 0 to 200, i.e. the inner wheel stops and
       the outer one runs at twice the mean. */
    *speed = g_base - (LINE_SPEED_DROP * abs(error10)) / 10;
    if (*speed < 0) *speed = 0;

    /* Half gain beyond one probe slot (see LINE_KNEE_ERR): the two outer
       sensors no longer slam the wheels to a full differential. */
    steer10 = error10;
    if (steer10 > LINE_KNEE_ERR)
    {
        steer10 = LINE_KNEE_ERR + (steer10 - LINE_KNEE_ERR) / LINE_KNEE_DIV;
    }
    else if (steer10 < -LINE_KNEE_ERR)
    {
        steer10 = -LINE_KNEE_ERR + (steer10 + LINE_KNEE_ERR) / LINE_KNEE_DIV;
    }

    /* Every command also looks at the route of the last 160ms: add the
       drift it implies, so a bend is anticipated instead of chased. */
    trend10 = (int)(((s32)g_trend_slope * LINE_TREND_LOOKAHEAD) >> 8);
    if (trend10 > LINE_TREND_MAX)  trend10 = LINE_TREND_MAX;
    if (trend10 < -LINE_TREND_MAX) trend10 = -LINE_TREND_MAX;
    steer10 += trend10;

    *turn100 = 100 - (g_line_kp * steer10) / 10;
    if (*turn100 < LINE_TURN_MIN) *turn100 = LINE_TURN_MIN;
    if (*turn100 > LINE_TURN_MAX) *turn100 = LINE_TURN_MAX;

    if (*speed < 0) *speed = 0;

    /* Remember the last valid target for the line-lost coast window: the
       smooth value, not the chopped one, so the coast keeps the steering
       intent instead of whatever half of the pulse happened to be last. */
    g_last_speed = *speed;
    g_last_turn100 = *turn100;

    /* Chopped steering: turn a while, run straight a while. An outer
       probe seeing the line means the car is already at the edge and
       needs continuous authority, so the chop is bypassed there. */
    if ((black & 0x11) == 0 && LINE_PULSE_STRAIGHT_MS > 0)
    {
        g_pulse_phase++;
        if (g_pulse_phase >= LINE_TICKS(LINE_PULSE_TURN_MS + LINE_PULSE_STRAIGHT_MS))
        {
            g_pulse_phase = 0;
        }
        if (g_pulse_phase >= LINE_TICKS(LINE_PULSE_TURN_MS))
        {
            *turn100 = 100;   /* straight phase of the cycle */
        }
    }
    else
    {
        g_pulse_phase = 0;
    }
}

/* 100us tick (10kHz): sample the five probes and run the whole steering
   decision. Only six GPIO reads and a handful of integer ops, so 10kHz
   still costs a few percent of the CPU and the car sees a bend within a
   tenth of a millisecond. */
void TIM4_IRQHandler(void)
{
    u8 lost;
    int error;
    int speed;
    int turn100;

    if (TIM_GetITStatus(TIM4, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM4, TIM_IT_Update);

        g_line = Sensor_Read();
        Line_Control(g_line, &speed, &turn100, &error, &lost);

        g_lost = lost;
        g_error = error;
        g_speed = speed;
        g_turn100 = turn100;

        if (lost)
        {
            if (g_lost_count < 60000) g_lost_count++;
        }
        else
        {
            if (g_lost_count != 0)
            {
                /* Back on the line: the stored route is already behind
                   the car, start a new one, and restart the steering
                   cycle from its turn phase. */
                Path_Reset();
                g_pulse_phase = 0;
            }
            g_lost_count = 0;
            g_last_line_error = error;
        }
    }
}

/* 5ms tick: encoders, speed PI, PWM. The line targets come from TIM4, so
   this loop only has to follow them; it stays at 5ms because the encoder
   needs a few counts per tick. */
void TIM1_UP_IRQHandler(void)
{
    int speed;
    int turn100;
    int left_target;
    int right_target;

    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

        g_encA = Encoder_Read_A_SW();
        g_encB = Encoder_Read_TIM3();

        /* Per-wheel measurement scale (per-mille, 1000 = unchanged).
           Applied to the value the speed loop sees, so if one encoder
           really produces more pulses per revolution both wheels are
           driven to the same real speed instead of the same count.
           The SA/SB totals use the scaled value, so they show what the
           loop itself believes. */
        g_encA = (g_encA * SPD_SCALE_A) / 1000;
        g_encB = (g_encB * SPD_SCALE_B) / 1000;
        g_encA_total += (u32)((g_encA >= 0) ? g_encA : -g_encA);
        g_encB_total += (u32)((g_encB >= 0) ? g_encB : -g_encB);

        /* Odometer for the route memory: the two wheels averaged, so a
           turn still advances the distance instead of cancelling out. */
        g_path_S += (g_encA + g_encB) / 2;
        if (g_lost_count == 0 && g_base != 0)
        {
            Path_Record();
        }

        speed = g_speed;
        turn100 = g_turn100;

        /* Start straight: for the first 300ms after start, ignore the
           line and give both wheels the same target. This prevents an
           immediate turn if the sensor is a little off-centre at the
           start line. Normal line following resumes after that. */
        if (g_start_ticks < START_STRAIGHT_TICKS)
        {
            g_start_ticks++;
            speed = g_base;
            turn100 = 100;
        }

#if MOTOR_TEST
        /* Bench test: ignore the line sensor, drive both wheels forward. */
        pidA.target = g_base;
        pidB.target = g_base;
        g_outA = SpeedPID_Update(&pidA, g_encA);
        g_outB = SpeedPID_Update(&pidB, g_encB);
#else
        if (g_base == 0 || g_lost_count > LINE_LOST_STOP)
        {
            pidA.target = 0;
            pidB.target = 0;
            g_outA = SpeedPID_Update(&pidA, g_encA);
            g_outB = SpeedPID_Update(&pidB, g_encB);
        }
        else
        {
            left_target  = speed * (200 - turn100) / 100;
            right_target = speed * turn100 / 100;

            if (left_target < 0)  left_target = 0;
            if (right_target < 0) right_target = 0;

#if LEFT_RIGHT_SWAP
            /* Swap the targets only if the physical A/B sides are
               opposite to the code's assumption. */
            pidA.target = right_target;
            pidB.target = left_target;
#else
            pidA.target = left_target;
            pidB.target = right_target;
#endif

            g_outA = SpeedPID_Update(&pidA, g_encA);
            g_outB = SpeedPID_Update(&pidB, g_encB);
        }
#endif

        Motor_Set(MOTOR_A, g_outA);
        Motor_Set(MOTOR_B, g_outB);
    }
}

static void ToggleRun(void)
{
    if (!g_running)
    {
        g_running = 1;
        g_base = DEFAULT_BASE;
        g_last_line_error = 0;
        g_lost_count = 0;
        g_start_ticks = 0;
        g_last_speed = 0;
        g_last_turn100 = 100;
        g_pulse_phase = 0;
        g_path_S = 0;
        Path_Reset();
        SpeedPID_Reset(&pidA);
        SpeedPID_Reset(&pidB);
        TIM3->CNT = 0;
        /* Fresh SA/SB totals for the next hand-push calibration. */
        g_encA_total = 0;
        g_encB_total = 0;
        LOG("RUN base=%d\r\n", g_base);
    }
    else
    {
        g_running = 0;
        g_base = 0;
        g_start_ticks = START_STRAIGHT_TICKS;
        g_path_S = 0;
        Path_Reset();
        SpeedPID_Reset(&pidA);
        SpeedPID_Reset(&pidB);
        Motor_Stop();
        g_encA_total = 0;
        g_encB_total = 0;
        LOG("STOP\r\n");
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
    LOG("  v20  base speed = 20 counts/tick\r\n");
    LOG("  k30  line turn gain = 30 (turn100 per sensor slot)\r\n");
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
            g_base = (int)value; g_running = (g_base != 0);
            LOG("base = %d\r\n", g_base); break;
        case 'k': case 'K':
            g_line_kp = (int)value;
            LOG("line Kp = %d\r\n", g_line_kp); break;
        case 't': case 'T':
            g_turn_scale = (int)value;
            LOG("turn scale = %d\r\n", g_turn_scale); break;
        case 'p': case 'P':
            g_speed_kp = value; pidA.kp = g_speed_kp; pidB.kp = g_speed_kp;
            LOG("speed Kp = %d.%d\r\n", (int)(g_speed_kp * 10) / 10, (int)(g_speed_kp * 10) % 10); break;
        case 'i': case 'I':
            g_speed_ki = value; pidA.ki = g_speed_ki; pidB.ki = g_speed_ki;
            LOG("speed Ki = %d.%02d\r\n", (int)(g_speed_ki * 100) / 100, (int)(g_speed_ki * 100) % 100); break;
        case 's': case 'S':
            g_base = 0; g_running = 0; g_last_line_error = 0; g_lost_count = 0;
            SpeedPID_Reset(&pidA); SpeedPID_Reset(&pidB); Motor_Stop();
            LOG("STOP\r\n"); break;
        case 'r': case 'R':
            g_base = 0; g_running = 0; g_last_line_error = 0; g_lost_count = 0;
            SpeedPID_Reset(&pidA); SpeedPID_Reset(&pidB);
            TIM3->CNT = 0; Motor_Stop();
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
#if USE_SERIAL
    uart_init(115200);
#endif

    OLED_Init();
    OLED_Clear();

    Timer1_Init((u16)(CTRL_PERIOD_MS * 10 - 1), 7199);
    Timer4_Init((u16)(100000 / LINE_TICK_HZ - 1), LINE_TIM_PSC);  /* 100kHz / 10 = 10kHz */

    LOG("\r\nFire expansion line-follow\r\n");
    LOG("Motor: PB10/PB11/PA4/PA5/PB8/PB9\r\n");
    LOG("Line: PB5/PB12/PA8/PB13/PB14\r\n");
    LOG("Debug UART: USART1 PA9/PA10, 115200\r\n");
    LOG("Encoder A: PB6/PB7, encoder B: PA6/PA7\r\n");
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
        /* Print the 5 line-sensor bits and PID state every 100ms.
           b0..b4 correspond to OUT1..OUT5; white = 1, black = 0. */
        if (++dbg_div >= 5)
        {
            u8 line_now = g_line;

            dbg_div = 0;
            printf("line=0x%02X %d%d%d%d%d run=%d base=%d lost=%d err=%d spd=%d turn=%d encA=%d encB=%d outA=%d outB=%d\r\n",
                   line_now,
                   (line_now >> 0) & 1,
                   (line_now >> 1) & 1,
                   (line_now >> 2) & 1,
                   (line_now >> 3) & 1,
                   (line_now >> 4) & 1,
                   g_running, g_base, g_lost, g_error, g_speed, g_turn100,
                   g_encA, g_encB, g_outA, g_outB);
        }
#endif

        /* OLED debug page, refresh slower than the serial output.
           Line1: sensor bits, Line2: error/turn, Line3: encoders,
           Line4: PID output A/B. */
        if (++oled_div >= 10)
        {
            oled_div = 0;

            OLED_ShowString(1, 1, "L:");
            OLED_ShowHexNum(1, 4, g_line, 2);
            OLED_ShowLineBits(g_line);
            /* Route tangent in Q8: the anticipation value while following
               the line, the longer memory value once it is lost. */
            OLED_ShowString(1, 12, "S");
            OLED_ShowSignedNum(1, 13, g_lost_mem ? g_mem_slope : g_trend_slope, 4);

#if ENC_A_DEBUG
            /* Temporary page: A/B speeds, raw PB0/PB1, per-channel edges. */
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
