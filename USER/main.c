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
    X1 PB5, X2 PB12, X3 PA8, X4 PB13, X5 PB14, X6 PA9, X7 PA10, X8 PB0

OLED:
    Fire expansion board OLED socket: 3V3, GND, PB6 (SCL), PB7 (SDA).
    Software I2C, SSD1306 address 0x78.

Reserved:
    OpenMV uses PA11/PA12 (reserved, no code yet).
    PB13/PB14 are also on the U6 TB6612 socket; do not plug the onboard
    TB6612 module when PB13/PB14 are used for the line sensor.

Heartbeat: PA1 red LED.
Button: PB15 onboard, active high.

TASK LAYER (added 2026-12-03 for competition basic task 1, "S -> E, park"):
    The car follows the one and only line from S, and at ~3850mm it stops
    correcting and drives a locked straight run into area E, then brakes and
    holds. Arrival is decided by ODOMETRY, not by a stop line: E has no stop
    line (rule explanation (7)); the only black line it crosses after J3 is
    the J3 junction itself, which is used as a mileage cross-check only.
    See the "Task layer" section below for the numbers and the reasoning.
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
       LINE_CORNER_DROP is a percentage, so it does not move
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
#define TURN_SCALE_PCT   65
#define TURN_SCALE(v)    (((v) * TURN_SCALE_PCT) / 100)

/* ---- line sampling tick ----------------------------------------------
   The 8 probes are only 8 digital inputs, so they are read on their own
   fast timer (TIM4) instead of once per control period. The chain is
   72MHz / (719+1) = 100kHz, then / (49+1) = 2kHz: one sample every 500us.
   It used to run at 10kHz (one sample per 100us); the sample->decision
   rate was lowered on purpose, so that a one-sample glitch is not consumed
   by the control loop before it can be checked against the next sample.
   At 0.2m/s 500us is 0.1mm of travel, still far below the 8mm probe pitch.
   The whole steering decision (error -> speed/turn) runs inside it.
   TIM1 still applies the targets to the speed PI every 5ms, because the
   encoder needs a few counts per tick to measure speed with usable
   resolution - that, not this sampling rate, is the real ceiling on how
   fast the wheels can react. */
#define LINE_TICK_HZ     10000                        /* line samples per second */
#define LINE_TICKS(ms)   ((ms) * (LINE_TICK_HZ / 1000))/* 10 ticks per ms */
#define LINE_TIM_PSC     719                          /* 72MHz / 720 = 100kHz */

#define DEFAULT_SPEED_KP 24.0f
#define DEFAULT_SPEED_KI 10.0f
#define LEFT_RIGHT_SWAP  0       /* 0: A gets the left target, B gets the right target */
#define START_STRAIGHT_TICKS CTRL_TICKS(300)  /* 300ms straight assist after start */
#define ENC_A_DEBUG      0       /* 1 = temporary encoder A debug page; 0 = normal E/T/OA/OB page */
#define DEFAULT_BASE     SCALE(7)   /* 10 counts/tick at 100% = straight speed */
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
   LINE_CORNER_DROP is the share of the mean speed given up at full lock
   (turn100 at 0 / 200): it now follows the steering command, not the raw
   error, so a saturated knee does not over-brake the outer lanes. 100 = the
   forward part reaches zero at full lock, 0 = turning never slows down. */
#define DEFAULT_LINE_KP  TURN_SCALE(SCALE(50))  /* 50 nominal -> 40 -> 26 */
#define LINE_TURN_MIN    0       /* clamp on turn100 (right-wheel share) */
#define LINE_TURN_MAX    200
/* Soft knee on the steering input. Full gain up to one probe slot of
   error, half gain beyond it: the two outer sensors detecting the line
   used to swing the wheels all the way (turn100 36 / 164), which throws
   the nose around. With the knee they stop at 52 / 148 while small
   errors keep exactly the same response. kp is untouched. */
#define LINE_KNEE_ERR    10      /* one slot, in tenths of a slot */
#define LINE_KNEE_DIV    2       /* slope beyond the knee: /2 = half gain */

/* ---- 误差一阶低通（治直线抖动） --------------------------------------
   8 路数字探头在"线正好压在两个探头之间"时，读数会在相邻两档之间来回跳，
   一档就是 error10 的 10 个单位（半个槽是 5）。控制律跑在 100µs 一拍上，
   但真正下发到速度环的是每 5ms 那一刻的瞬时值——等于从 50 个采样里随机挑一个
   当平均值用，于是直线上左右轮目标在 6/6 和 5/7 之间来回蹦，车就抖。
   这里加一阶低通，时间常数按"除数 × 0.1ms"算、而不是按采样个数算，换控制
   周期时只改这个除数：
       τ ≈ LINE_ERR_FILT_DIV × 0.1ms = 80 × 0.1ms = 8ms
   0.2m/s 下 8ms 只走 1.6mm，远小于 8mm 的探头间距，几乎不引入转向迟滞。
   状态存 Q8（error10 << 8），避免整数除法把小于除数的差值抹成 0（死区）。
   LINE_ERR_FILT_DIV = 1 表示直通，即关闭滤波。 */
#define LINE_ERR_FILT_DIV  80

/* ---- 轮速目标上限（教程里唯一真正值得抄的工程细节） ------------------
   目标单位是"每 5ms 的编码器计数"，速度环用 SPEED_KFF 把它换成 PWM：
       目标 8 计数/拍 → 360 × 8 = 2880 PWM（标称直行速度，占空比 41%）
   目标一旦超过 PWM_MAX / SPEED_KFF = 7000 / 360 = 19，桥也输出不了这么多，
   增量式 PI 会顶着限幅继续积分（windup），等目标回落时就会过冲一下。
   19 计数/拍 = 3800 计数/s ≈ 0.50m/s，是标称值的两倍，正常循迹永远碰不到；
   这一步是防"改参数/改标定把 base 调大"时的失控。下限 0 在同一处钳。 */
#define LINE_TARGET_MAX  (PWM_MAX / 360)   /* 19 counts/tick，360 = SPEED_KFF */

/* ---- 基线兼容开关（2026-12-04，t32） ----------------------------------
   用户反馈"改完的循迹手感不如开启 Agent_teams 之前那个存档"。t31 拿
   `6f247d3`（存档提交）逐值对照过：普通循迹的差异只有下面三处，前两处
   在 5ms 速度环里，第三处在 100µs 转向中断里。全部做成宏，默认 = 当前
   版本（t18 三项手感 + t23 健壮性），三行一起改即回到 6f247d3：

     LINE_COAST_EXTRAP   丢线后 0~500ms 的滑行段
                           0 = 按记忆斜率继续打舵（当前，治弯里丢线冲出去）
                           1 = 冻结丢线瞬间的舵角（6f247d3 的惯性滑行）
     LINE_ERR_FILT_DIV   误差一阶低通（见上面的注释）
                           64 = 开（当前）；改 1 = 直通（6f247d3 没有低通）
     LINE_TARGET_MAX     进速度环前的目标上限
                           19 = 开（当前）；改 200 = 等效关闭（6f247d3 无钳位）

   注意：起步段不在此开关覆盖范围内。6f247d3 是"上电后 300ms 定时直行"，
   现在由任务机的 200mm 里程屏蔽接管（main.c 里 TASK_FOLLOW && odo<200），
   要把 300ms 塞回来必须动 E 状态机，不在本次范围内。
   改完必须重新编译（Keil -r 全量），Program Size 会跟着变。 */
#define LINE_COAST_EXTRAP  0   /* 0 = 记忆外推（当前）, 1 = 冻结舵角（6f247d3） */

/* Chopped steering: instead of holding the computed turn forever, the
   car turns for LINE_PULSE_TURN_MS and then runs straight for
   LINE_PULSE_STRAIGHT_MS, repeating. Average correction is the duty
   cycle, so the defaults (80 / 40) turn about two thirds as hard but in
   distinct bursts, which stops one long correction from dragging the
   nose across the track. Bypassed entirely while an outer probe sees
   the line. Set LINE_PULSE_STRAIGHT_MS to 0 for continuous steering. */
#define LINE_PULSE_TURN_MS      80
#define LINE_PULSE_STRAIGHT_MS  20
/* Chop only when the correction is big. Near the centre a 20ms hole in
   the correction is just a periodic kick that feeds the straight-line
   weave; there the steering is applied continuously. */
#define LINE_CHOP_MIN           30
/* Slew limit on the applied turn100, units per 5ms control tick. One
   probe slot moves the command by 2*kp = 48 units; spending that in one
   tick is what turns a bend exit into a left-right weave. */
#define LINE_TURN_SLEW          10
/* 转弯时前进分量的削减：按实际舵量 |turn100-100|（0…100）成比例，
   100 表示满舵时前进分量降到 0，半个舵量时只降一半。它跟的是"转向
   有多大"，不是误差有多大——拐点软化之后舵量会饱和，按误差扣速度会
   把最外圈扣得比实际转向更狠。0 = 转弯不减速。 */
#define LINE_CORNER_DROP  110
/* Corrections smaller than this do not slow the car down. Without it a
   straight-line weave (corr 12-24, i.e. half a probe slot) also pumps the
   speed up and down, which is a second oscillator feeding the weave. */
#define LINE_CORNER_MIN   20
/* 弯道降速的平滑与滞回（见 Line_Control）：瞬时舵量在直线上是"交替大"、
   在弯道里是"持续大"。用 τ≈16ms 的低通 + 30/18 滞回把两者分开，直线完全
   不降速，弯道照降。FILT_DIV 按 500us 的采样周期算：32 × 500us ≈ 16ms。
   关闭这套（退回瞬时降速）把 LINE_CORNER_ON 设 0 即可。 */
#define LINE_CORNER_FILT_DIV 160
#define LINE_CORNER_ON    26
#define LINE_CORNER_OFF   16
/* 用户 2026-12-04 的思路：中间三路（bit1/bit2/bit3）同时压线，说明车基本
   骑在线上，这时不叠加记忆斜率/趋势前馈，直接把舵量归零走直线试一下。
   1 = 启用，0 = 退回原来的纯比例控制。 */
#define LINE_MID3_STRAIGHT 1
#define DEFAULT_TURN_SCALE 10
#define LINE_LOST_STOP   LINE_TICKS(2000)  /* 2000ms total */
/* Route memory (remember the path, go back to it after losing the line).
   While the line is visible the car keeps the last 640ms of (distance,
   sideways error). When the line disappears the stored trend says where
   the route went, and the lost branch steers along that memory instead
   of just coasting straight. See Path_* below.
      PATH_LEN      samples kept (128 * 5ms = 640ms of route, ~13cm at the
                    current speed - long enough to hold a whole bend)
      PATH_MIN_DS   minimum odometer span for a usable slope (counts) */
#define PATH_LEN          128
#define PATH_MIN_DS       6
/* The return-to-route slope is measured across the whole memory, so the
   chord is long and its direction is the bend's, not one sample's noise.
   The anticipation slope uses only the recent tail: a long window would
   average away a tight corner and steer late. */
#define PATH_SLOPE_PTS    PATH_LEN   /* 640ms: used when the line is lost */
#define PATH_TREND_PTS    48         /* 240ms: long window, smooth slope */
/* Anticipation from the remembered route. Every steering command adds the
   drift of the recent route, evaluated LINE_TREND_LOOKAHEAD counts
   ahead of the nose: the car starts correcting a bend before the error has
   built up, instead of after. 0 in LINE_TREND_LOOKAHEAD disables it. */
#define LINE_TREND_LOOKAHEAD  64   /* odometer counts (~11mm of travel) */
#define LINE_TREND_MAX    6        /* clamp, tenths of a probe slot */
#define LINE_TREND_GATE   10       /* only near the centre: no D at full lock */
/* Line-lost memory steering:
     LINE_MEM_TICKS    how long it is allowed to run (after the coast)
     LINE_MEM_SPEED    mean speed while following the memory, counts/tick
     LINE_MEM_KP       how hard it turns back onto the remembered route
     LINE_MEM_MAX_ERR  clamp on the predicted error, tenths of a slot */
#define LINE_MEM_SPEED    SCALE(5)    /* 5 at 100%：记忆回切的速度 */
#define LINE_MEM_KP       SCALE(25)   /* 25 at 100%：丢线时速度低，增益要够 */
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
#define LINE_HOLD_TICKS  LINE_TICKS(250)   /* 250ms low-speed coast */
#define LINE_MEM_RUN_MS  1500              /* how long the memory steers, ms */
#define LINE_MEM_TICKS   (LINE_HOLD_TICKS + LINE_TICKS(LINE_MEM_RUN_MS))
/* 直线丢线的搜索摆动（见 Line_Control 的 g_lost_straight 分支）。
   直线丢线时按记忆一直直走没有意义——只会一直在"丢线"状态里往前蹭。
   改成：先直行 LOST_STRAIGHT_GO_MS，再朝一边摆 LOST_SWING_MS，
   再朝另一边摆 LOST_SWING_MS，两个方向都没压到线就停。
   LOST_STRAIGHT_TURN / LOST_STRAIGHT_ERR 是"刚才确实在走直线"的判据：
   舵量接近中位、误差不超过一个槽。弯道丢线不走这里，仍沿用记忆回切。 */
#define LOST_STRAIGHT_TURN  10   /* |turn100-100| <= 10 => 直线 */
#define LOST_STRAIGHT_ERR   10   /* 且 |丢线前误差| <= 一个槽 */
#define LOST_STRAIGHT_GO_MS 250  /* 先按记忆直行多久 */
#define LOST_SWING_MS       300  /* 每个方向摆多久 */
#define LOST_SWING_TURN     35   /* 摆动的 turn100 偏移：35 => 65/135 */
#define LOST_SWING_SPEED    4    /* 摆动时的速度，编码器计数/5ms */
/* 丢线期间的前进速度与舵量上限：速度必须留在电机死区之上（2~3 计数只有
   700~1100 PWM，TB6612 带不动，车会趴窝），但又不能按全速滑行。
   LOCAST 用于直线丢线的直行段，CURVE 用于弯道丢线的连续转向段。 */
#define LOST_COAST_SPEED    5
#define LOST_CURVE_SPEED    4
#define LINE_LOST_TURN_LIM  35
/* 重见线后舵量归位的时间：丢线期间舵量可能到 172，直接跳回正常值车会
   猛地一甩；这段时间内从"丢线时的舵量"线性过渡到实时算出的舵量。 */
#define LINE_RECOVER_MS     800
/* 循迹模块从 5 路换成 Yeabot LineFollower-8CH（8 路）：bit0 = 最左（X1），
   bit7 = 最右（X8），黑 = 0、白 = 1。8 路时一个"槽距"仍然算 10 个单位，
   所以误差范围是 ±35（±3.5 个槽）。LINE_REVERSE = 1 会把 8 位整串镜像，
   模块装反了（车往反方向打舵）时改这一个宏即可。 */
#define SENSOR_CH        8
#define SENSOR_MASK      0xFFu
#define LINE_REVERSE     1
#define BUTTON_ACTIVE_LOW 0      /* onboard PB15 is active high */

/* ---- 模块物理尺寸（距离参考） ------------------------------------------
   商品页规格：8 个红外探头、相邻间距 8mm，感知宽度 7×8 = 56mm；标称检测
   距离 1mm~10cm，装车建议离地 SENSOR_MOUNT_MM 左右（太高副光斑变小、
   太低容易蹭到胶带）。这组数只当"距离参考"用，不在控制律里硬用：
   一个探头槽 = 8mm，下面 LINE_EDGE_CONFIRM_MS 就是按"车走过半个槽距要
   多久"换算出来的，和名义车速绑在一起。 */
#define SENSOR_PITCH_MM   8
#define SENSOR_SPAN_MM    (SENSOR_PITCH_MM * (SENSOR_CH - 1))
#define SENSOR_MOUNT_MM   10
#define LINE_RUN_MM_S     200     /* 名义车速 0.2m/s，只用于 mm -> ms 换算 */
/* ---- 检测置信度（抗最远端/附近的孤立误判） ----------------------------
   现象：直线行驶时 X1/X8（或 X2/X7）偶尔报黑，按满舵算会把车头一甩，
   而中间几路明明是白的——这是反光/边缘的孤立检测，不是线真的跑到边上。
   规则（只动最外侧两路，X3~X6 的判定一律不变）：
     1) 孤立远端（自己黑、更靠中间的邻居也白）+ 中间 X3~X6 有黑：
        只剔除"刚出现"的外侧（连续报黑不足 LINE_EDGE_CONFIRM_TICKS），
        置信度 65；连续超过该时间说明是真弯，保留该路，置信度 90；
     2) 孤立远端单独出现、且上一拍误差还很小（车正走直线）：要连续
        LINE_EDGE_CONFIRM_TICKS 拍都报黑才采信（半个槽距÷车速 ≈ 10ms），
        确认前置信度 38（低于 LINE_CONF_MIN，这一拍保持上一拍输出），
        确认后置信度 85；
     3) 其他情况按原逻辑采信，置信度 100。
   置信度存 g_line_conf（0~100），OLED 第 3 行 C 字段显示。 */
#define LINE_CONF_MIN        40
#define LINE_CONF_EDGE_DROP  35
#define LINE_CONF_EDGE_WAIT  38
#define LINE_CONF_EDGE_KEEP  90
#define LINE_CONF_ENABLE     0        /* 置信度过滤总开关：0 = 关闭（对照实验），1 = 开启 */
#define LINE_EDGE_CONFIRM_MS     ((SENSOR_PITCH_MM * 1000) / (4 * LINE_RUN_MM_S))
#define LINE_EDGE_CONFIRM_TICKS  LINE_TICKS(LINE_EDGE_CONFIRM_MS)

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

/* ====================== Task layer: S -> E, park ======================
   Competition basic requirement (1), worth 10 points. What the rules ask
   for, verbatim from B题规则_全文.txt:84-86 and the field notes:
     - the whole car stops inside area E,
     - a sound or light prompt is given,
     - the run is <= 45s from the start key and nobody touches the car,
     - the car's projection stays inside the red border.
   "The whole body must cross the black stop line" appears only in basic
   requirement (3) (areas A-D). Area E has NO stop line at all - rule
   explanation (7) says so, and the map confirms it: the nearest black line
   is 379mm behind the bag centre, while E is 400mm deep.
   So arrival cannot be triggered by "all five probes black". It is decided
   by odometry, with the J3 junction full-black event as a cross-check.

   Geometry (read off the field drawing, 1px = 0.35278mm, car 250x200mm).
   NOTE ON THE RULER (t8): the drawing can be measured two ways that differ
   by 4.25% - an 8-neighbour pixel skeleton reads 4141mm from S to J3, while
   the sigma=8mm smoothed centre line reads 3972mm. The smoothed one is the
   true arc length (the pixel skeleton over-counts every diagonal by up to
   8.2%; three independent checks agree with the smooth value to +-1.5%:
   bottom straight 1031 vs 1033 analytic, U-turn 860 vs 871 analytic,
   main stem 915 vs 907 analytic while the pixel ruler says 998 there).
   ALL constants below are true millimetres from the smoothed centre line.
   Mixing the two rulers is what put the old stop 50mm outside the far wall.
     S (211,2918) -> straight 1031 -> U turn R~300 x 860 -> west 332 ->
     S-bend 450 -> left arc R~900 x 1015 -> straight 249
       = cut point at 3847mm (nominal 3850) along the centre line, (737,1173).
     At the cut point the nose is already at 25.4deg, the axis of the E
     niche is 25.44deg, so no extra steering is needed: lock both wheels
     equal and drive 480mm; the car centre then sits on the bag centre
     (1170,967). The cut point has a tolerance band of 3775..3900mm: a late
     cut only costs fore/aft room (the heading barely moves, +-75mm of cut
     moves it 0.1deg) because this stretch of route is straight.
     The straight run crosses the J3 junction at 125.0mm after the cut (J3
     sits at 3970mm, i.e. 120mm past the nominal cut). There the sensor row
     is square to the black line (the stem runs at 90.0deg to the heading),
     so all five probes go black for one sweep - the same signature as the
     A-D stop lines. That is why it can only be a cross-check: stopping
     there would leave the car 355mm short of the bag centre, and using it
     to "find the line again" would drag the nose into the CD/AB edges.
     Distance from the cut point to the far wall of E is 679.4mm; the mouth
     line is 279.6mm out (odometer 4127), so the bag centre at 4330mm is
     200mm inside the mouth - which is also the fore/aft centre of the
     400mm-deep niche, i.e. the stop point has +-75mm of room either way
     (with the car centre on the bag centre: nose at 480+125 = 605mm from
     the cut, still 74mm short of the far wall at 679.4mm; tail at
     480-125 = 355mm from the cut, 75mm inside the mouth line).

   Everything here is per control tick / per count, so the numbers stay
   valid if CTRL_PERIOD_MS changes. */

/* ---- odometry --------------------------------------------------------
   One count is 1/1560 of a wheel revolution on a 65mm wheel:
       pi * 65mm / 1560 = 130.9um ~= 131um
   The 0.07% rounding error is 3mm over the 4.5m course, far below the 4.25%
   spread between the two ways the drawing can be measured (4141mm via the
   pixel skeleton vs 3972mm via the smoothed centre line - see the ruler note
   above; 131um is the value for the 65mm wheel either way). The scale that
   matters is CALIBRATION: push the car straight by hand for exactly one
   metre with the motors off, read "A:"/"B:" on OLED line 4, and set
   UM_PER_COUNT to 2000000 / (dSA + dSB) (round to the nearest unit).
   Do not run the task before that - 2% on 4.3m is 86mm, and E only has
   +-75mm of fore/aft room. */
/* (65mm wheel, 13-line encoder x4 = 1560 counts/rev through the 30:1 box;
   those two numbers only live in this comment so that no dead macro sits in
   the file - the value that gets calibrated is UM_PER_COUNT below.) */
#define UM_PER_COUNT            176     /* measured 2026-12-04: 350mm -> 2047+1932 counts */
/* B4: if pushing the car forward makes the odometer count DOWN, set this to
   -1 instead of editing any logic. Sign check: push 200mm by hand and watch
   "D:" on OLED line 2 - it must grow. */
#define ODO_SIGN                (+1)
/* The odometer accumulates the RAW SUM of both wheels (before SPD_SCALE_A/B,
   so wheel-speed balancing cannot skew the distance) and no division happens
   inside the loop, so the old (A+B)/2 truncation - ~29mm short over the 4.5m
   course, i.e. a stop point shifted backwards - cannot accumulate either.
   mm = sum * UM_PER_COUNT / 2000, the /2 undoing the two-wheel sum; +1000
   makes it round to nearest instead of truncating. 32-bit overflow would need
   sum > 16.4e6 counts (~1km), the course is 4.5m. */
#define ODO_MM(sum2)            ((((sum2) * UM_PER_COUNT) + 1000) / 2000)

/* ---- course constants (mm of centre-line travel from the start line) ---
   TRUE millimetres on the sigma=8mm smoothed centre line (t8 conclusion,
   +-1.5%). Do not re-derive them from the pixel skeleton: that ruler reads
   4.25% long, and the old 4000/479 pair derived from it parked the car
   centre ~50mm past the far wall of E, i.e. outside the field.
   The J3 window is the only number that is not a pure distance: it is a
   +-2.6% band around E_J3_MM. */
#define START_MASK_MM     200   /* ignore black events for the first 200mm   */
#define E_CUT_MM         3850   /* stop correcting, lock the wheels straight */
#define E_CUT_ENABLE        0  /* 0 = 不切直线，一直循迹（诊断用）；1 = 正常切 */
#define E_RUN_MM          480   /* cut point -> bag centre (479.5 true)      */
#define E_J3_MM          3970   /* J3 junction at the S start (3972 true)    */
/* The odometer is zeroed at the button press, so E_J3_MM only holds for a
   start on the S line. J3 itself is a physical point, so the search window is
   made wide enough to find it from any start position: the route has no other
   crossing this late, so the first junction after E_J_SEARCH_LO is J3.
   (This used to be a +-2.6% band around 3970, which lost J3 completely when
   the car was started further down the track.) */
#define E_J_SEARCH_LO    3000   /* a junction after this counts as J3        */
#define E_J_SEARCH_HI    4700   /* ... and before this                       */
#define E_J_TO_STOP_MM    355   /* J3 -> bag centre = 479.5 - 125.0          */
/* E-approach anchors relative to J3, so a different start position does not
   move the creep trigger the way an absolute odometer threshold does. */
#define E_J_TO_CREEP_MM   250   /* J3 -> "at the bay mouth" (355 - guard)    */
#define E_J_EMAX_MM       700   /* J3 -> give up following and creep in      */
/* Short brake at 0.21m/s still travels ~15-25mm, so trigger the brake this
   much before the target. Tune on the floor with a tape measure. */
#define E_BRAKE_LEAD_MM    20
/* E-mouth creep. When the lost-line fallback parks the car just short of the
   bay (near J3, see Task_NearBay), stand still for E_CREEP_HOLD_MS and then
   drive both wheels straight for E_CREEP_MM at E_CREEP_SPEED, so the car
   centre ends up inside the parking band. The band in the read-out document
   is 125..265mm behind the mouth line (measured to the car centre); 150mm is
   a first guess, tune it with a tape measure. */
#define E_CREEP_MM        470
#define E_CREEP_SPEED       4
#define E_CREEP_HOLD_MS   150
#define E_CREEP_FROM_MM  3800
/* Inside the E approach the bay mouth is the end of the line, so the general
   2000ms lost-line window is far too late: the car would coast on the memory
   route and the E_MAX_MM guard would end the run first (that is what happened
   on 2026-12-07: phase showed EMAX, the creep never started). Park the car
   after a short loss instead, then creep. */
#define E_CREEP_LOST_MS   300
#define E_CREEP_HOLD_TICKS (E_CREEP_HOLD_MS / CTRL_PERIOD_MS)
/* Failsafe: if the odometer never reports the stop, kill the drive here.
   With the cut at 3850 the E mouth line sits at odometer 4127 (279.6mm past
   the true cut at 3847) and the far wall at 4527. The car front is 125mm
   ahead of the odometer point, so at 4370 the front is 645mm past the cut
   and 34mm short of the far wall. t8 derives the limit from the other side:
   the projection must keep >=10mm inside the red border after masking, which
   needs <=4382; minus the 20mm brake lead and 15mm of slack gives 4370.
   A late J3 re-anchor is clamped to this value (Task_SetStopOdo), so the
   guard is never the thing that ends a planned stop: the arrival test runs
   first in the same tick and this only catches a target that was never
   reached. */
#define E_MAX_MM         4370
#define TASK_TIMEOUT_TICKS  (45000 / CTRL_PERIOD_MS)  /* 45s = 9000 ticks */
/* The J event needs 6 of 8 probes black for 3 control ticks in a row.
   It sweeps the band in ~140ms at 0.21m/s, i.e. ~28 ticks, so 3 is a
   debounce, not a rate limit. (Was 4 of 5 with the old 5-way module;
   with 8 probes 4 would trigger on ordinary curves, so 6 = 75%.) */
#define J_BLACK_MIN        6
#define J_HITS_NEEDED      3

/* ---- task state ------------------------------------------------------ */
typedef enum
{
    TASK_IDLE = 0,   /* not started / already reported                       */
    TASK_FOLLOW,     /* follow the line, odometer below E_CUT_MM             */
    TASK_CREEP,      /* stopped at the E mouth, creeping into the bay        */
    TASK_STRAIGHT,   /* locked straight run from the cut point               */
    TASK_BRAKE,      /* braking + holding; TIM1 must not touch the bridge    */
    TASK_DONE,       /* parked inside E, prompt given                        */
    TASK_TIMEOUT,    /* 45s expired                                          */
    TASK_OVERMILE,   /* ran past E_MAX_MM without stopping                   */
    TASK_ABORT       /* stopped by hand from the key                         */
} TaskPhase;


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

/* Shared with the 5ms TIM1 handler: the speed loop reads and rewrites the
   whole struct (floats included) every tick, while the main loop resets it
   when a run starts. volatile keeps the compiler from caching fields in a
   register across the ISR; the main-loop resets additionally run inside a
   TIM1 update-interrupt mask (see Task_Start) so a float store is never
   torn by the ISR landing in the middle of it. */
volatile SpeedPID pidA;
volatile SpeedPID pidB;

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
static volatile int g_last_line_error = 0;  /* written by TIM4, read below */
static volatile int g_last_speed = 0;      /* last speed with the line seen */
static volatile int g_last_turn100 = 100;  /* last turn ratio with the line seen */
/* 回到线上后的舵量平滑归位（LINE_RECOVER_MS）：丢线期间舵量可能被记忆/
   摆动打到 172，重见线后如果直接跳回正常值，车会猛地一甩。TIM4 判定
   "重新看见线"时把当时的舵量存进 g_recover_turn 并装载倒计时。 */
static volatile u16 g_recover_left = 0;
static volatile int g_recover_turn = 100;
static u8 g_running = 0;

/* Route memory: while the line is visible the car stores the pair
   (own travelled distance, sideways error), i.e. a short piece of the
   line it just followed. After the line disappears, the trend of that
   piece says where the route went, so the car can steer back onto it
   instead of coasting off into the outside of the turn. */
/* The buffer below is touched by both timer handlers: TIM4 appends to it
   (Path_Record / Path_Latch / Path_Reset from the 2kHz loop) and TIM1
   reads it (Path_Record runs from the 5ms loop as well, and reads
   g_line_error10 and the ring indices). TIM1 preempts TIM4, so the whole
   ring must be volatile and every reset must run inside a TIM1 mask —
   see Path_Reset(). */
static volatile s32 g_path_S = 0;    /* odometer, counts (both wheels) */
static volatile s32  path_S[PATH_LEN];
static volatile s16  path_e[PATH_LEN];
static volatile u8   path_i = 0;
static volatile u8   path_n = 0;
static volatile int  g_line_error10 = 0;      /* error10 of the latest good sample */
static volatile s16  g_mem_e_last = 0;        /* error10 when the line was lost */
static volatile s16  g_mem_slope = 0;         /* error10 per count, Q8, long window */
static volatile s16  g_trend_slope = 0;       /* error10 per count, Q8, short window */
static volatile s32  g_mem_S_lost = 0;        /* odometer when the line was lost */
static volatile u8 g_lost_mem = 0;   /* 1 = steering from the memory */
static volatile u8 g_lost_straight = 0;  /* 1 = 这次是直线丢线，走搜索摆 */
static volatile s8 g_lost_dir = 1;       /* 先往哪边摆：+1 = 左，-1 = 右 */
static volatile u16 g_pulse_phase = 0;  /* chopped-steering phase counter */
static volatile int g_turn_applied = 100; /* slew-limited command actually sent */

/* Sub-count target resolution (Q4 carry, sigma-delta). At base 6 counts/5ms a
   whole count is 17% of the speed, and speed*ratio/100 truncates: a 76%
   command lands on 67%. The steering then moves in whole-count steps and the
   car chatters between them. Carrying the remainder into the next 5ms tick
   makes the *average* target exact, which is what the PI integrates. */
static int g_tgt_acc_a = 0;
static int g_tgt_acc_b = 0;
/* 误差低通状态，Q8 定点：值 = 滤波后的 error10 × 256。见 LINE_ERR_FILT_DIV。
   TIM4 里每拍更新（2kHz），Task_Start（主循环）清零，所以是 volatile；
   单字 32 位对齐写是原子的，主循环的清零不需要额外屏蔽。 */
static volatile s32 g_err_filt_q8 = 0;

/* 弯道降速用的平滑舵量（Q4）与滞回状态。见 LINE_CORNER_FILT_DIV。
   TIM4 每拍更新，Task_Start 清零。 */
static volatile s32 g_corr_filt_q4 = 0;
static volatile u8  g_corner_on = 0;

/* Task layer state. */
static volatile TaskPhase g_task_phase = TASK_IDLE;
static volatile u8  g_task_active = 0;   /* 1 while FOLLOW/STRAIGHT         */
static volatile u8  g_task_stop_req = 0; /* 1 = main loop must park + prompt*/
static volatile u8  g_task_led_hold = 0; /* 1 = main loop must not blink PA1*/
static volatile s32 g_odo_counts = 0;    /* signed, LEFT + RIGHT raw counts    */
static volatile u32 g_task_ticks = 0;    /* 5ms ticks since the start key    */
static volatile u8  g_black_now = 0;     /* black probes in the last tick    */
static volatile u8  g_line_conf = 100;   /* 0..100 confidence of last sample */
static u16 g_edge_cnt[SENSOR_CH];        /* consecutive black samples per probe */
static volatile u8  g_black_hits = 0;    /* consecutive >=J_BLACK_MIN ticks   */
static volatile u8  g_j_seen = 0;        /* J3 cross-check latched           */
static volatile u8  g_cut_done = 0;      /* 1 once the straight run started  */
static volatile s32 g_cut_odo_mm = 0;
static volatile s32 g_stop_odo_mm = 0;   /* odometer at which to brake       */
static volatile s32 g_j_odo_mm = -1;     /* odometer when J3 was seen        */
static volatile s32 g_creep_stop_odo_mm = 0;
static volatile u16 g_creep_ticks = 0;

#if ENC_A_DEBUG
static void OLED_ShowLineBits(u8 bits)
{
    u8 i;

    /* Show X1..X8 from left to right (bit0 first), matching the
       serial output's b0..b7 order. */
    for (i = 0; i < SENSOR_CH; i++)
    {
        OLED_ShowChar(1, 7 + i, (char)('0' + ((bits >> i) & 1)));
    }
}
#endif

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

/* 8 路模块在 GPIO 模式下每路输出比较器的开关量，极性沿用原来 5 路模块：
   检测到黑线输出 0、白底输出 1（0 = 检测到、1 = 未检测到）。探头 LED
   亮灭和输出电平不是一回事，别按灯猜极性；所有用到黑色的地方都走这个
   函数，换模块时只改 SENSOR_BLACK_HIGH 一处。 */
#define SENSOR_BLACK_HIGH 0

static u8 Line_BlackBits(u8 s)
{
#if SENSOR_BLACK_HIGH
    return (u8)(s & SENSOR_MASK);
#else
    return (u8)((~s) & SENSOR_MASK);
#endif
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

/* ---- TIM1 update-interrupt guard --------------------------------------
   The route ring is written from both timer handlers, so a writer that is
   not TIM1 has to keep TIM1 out while it stores. Save/restore instead of a
   bare disable, because Path_Reset() is itself called from Task_Start()
   inside such a mask: a nested ENABLE would reopen the window early. */
static int Tim1_IT_Mask(void)
{
    int was = (TIM1->DIER & TIM_DIER_UIE) ? 1 : 0;

    TIM_ITConfig(TIM1, TIM_IT_Update, DISABLE);
    return was;
}

static void Tim1_IT_Restore(int was)
{
    if (was)
    {
        TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
    }
}

static void Path_Reset(void)
{
    int was = Tim1_IT_Mask();

    path_i = 0;
    path_n = 0;
    g_line_error10 = 0;
    g_mem_e_last = 0;
    g_mem_slope = 0;
    g_trend_slope = 0;
    g_mem_S_lost = 0;
    g_lost_mem = 0;

    Tim1_IT_Restore(was);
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

/* ======================= task layer helpers ========================== */

static const char *Task_PhaseName(TaskPhase p)
{
    switch (p)
    {
        case TASK_FOLLOW:   return "LINE";
        case TASK_CREEP:    return "CREEP";
        case TASK_STRAIGHT: return "STRT";
        case TASK_BRAKE:    return "BRAK";
        case TASK_DONE:     return "DONE";
        case TASK_TIMEOUT:  return "TMOUT";
        case TASK_OVERMILE: return "EMAX";
        case TASK_ABORT:    return "ABORT";
        default:            return "IDLE";
    }
}

static s32 Task_OdoMm(void)
{
    return ODO_MM(g_odo_counts);
}

/* Plan where to brake. Clamped to E_MAX_MM: a re-anchor near the top of the
   J3 window asks for odo+355-20, which can land past the guard; without the
   clamp the target would sit beyond the reachable mileage and the safety net
   would end the run as OVERMILE instead of DONE at 4370. */
static void Task_SetStopOdo(s32 mm)
{
    if (mm > E_MAX_MM)
    {
        mm = E_MAX_MM;
    }
    g_stop_odo_mm = mm;
}

/* Black probes in one sample (the probes read black = 0, white = 1). */
static u8 Black_Count(u8 line)
{
    u8 v = Line_BlackBits(line);
    u8 n = 0;

    while (v != 0)
    {
        n = (u8)(n + (v & 1));
        v >>= 1;
    }
    return n;
}

/* Bring the car back to a known state and start the run. Motor_Hold() took
   PB10/PB11 away from TIM2 for the previous "parked" state, so hand them
   back to the timer first. */
static void Task_Start(void)
{
    int was;

    pwm_init(7199, 0);
    Motor_Stop();

    /* Everything below is state the 5ms handler also touches (PID floats,
       route ring, odometer, task phase). Mask TIM1 for the handful of
       stores; Path_Reset() nests its own mask, which is why the guard is
       save/restore. */
    was = Tim1_IT_Mask();

    g_running = 1;
    g_base = DEFAULT_BASE;
    g_last_line_error = 0;
    g_lost_count = 0;
    g_start_ticks = 0;
    g_last_speed = 0;
    g_last_turn100 = 100;
    g_pulse_phase = 0;
    g_turn_applied = 100;
    g_recover_left = 0;  /* 新一轮从实时舵量起步，不带上一轮的归位进度 */
    g_corr_filt_q4 = 0;  /* 弯道降速的平滑量也从头开始，别带着上一轮的值 */
    g_corner_on = 0;
    g_err_filt_q8 = 0;   /* 低通从"正中间"起步，别把上一轮的误差带进新一轮 */
    g_path_S = 0;
    Path_Reset();
    SpeedPID_Reset(&pidA);
    SpeedPID_Reset(&pidB);
    TIM3->CNT = 0;
    g_encA_total = 0;
    g_encB_total = 0;

    g_odo_counts = 0;
    g_task_ticks = 0;
    g_black_now = 0;
    g_black_hits = 0;
    g_j_seen = 0;
    g_j_odo_mm = -1;
    g_cut_done = 0;
    g_cut_odo_mm = 0;
    g_stop_odo_mm = 0;
    g_creep_stop_odo_mm = 0;
    g_creep_ticks = 0;
    g_task_led_hold = 0;
    g_task_stop_req = 0;
    g_task_active = 1;
    g_task_phase = TASK_FOLLOW;

    Tim1_IT_Restore(was);

    LOG("TASK START base=%d\r\n", g_base);
}

/* Ask for a stop and put the bridge into short-brake IMMEDIATELY.
   M4: doing the brake from the main loop leaves the bridge on the last PWM
   value until the next main-loop pass, which waits on delay_ms(10) and on
   the OLED frame (10-30ms total) - at 0.21m/s that is up to 6mm of random
   travel, i.e. an unrepeatable stop point. TIM_SetCompare and GPIO writes
   are safe from the 5ms interrupt, so the brake happens here and the
   main loop only does the blocking part (120ms delay, Hold, light prompt)
   in Task_Park(). */
static void Task_RequestStop(TaskPhase why)
{
    g_task_phase = why;
    g_task_active = 0;
    g_running = 0;
    g_base = 0;
    g_lost_count = 0;
    g_task_stop_req = 1;

    Motor_Brake(MOTOR_A);
    Motor_Brake(MOTOR_B);

    LOG("TASK STOP req phase=%d odo=%dm j=%d\r\n", why, (int)Task_OdoMm(), g_j_seen);
}

/* The car has been stopped just short of the E bay by the lost-line fallback.
   Hold it still for E_CREEP_HOLD_MS, then drive both wheels straight for
   E_CREEP_MM so the centre ends up in the parking band. The line is gone on
   purpose from here, so the lost-line branch must not touch this phase. */
static void Task_StartCreep(s32 odo)
{
    g_task_phase = TASK_CREEP;
    g_task_active = 1;
    g_creep_ticks = 0;
    g_creep_stop_odo_mm = odo + E_CREEP_MM;
    g_stop_odo_mm = g_creep_stop_odo_mm;   /* so the OLED S: field shows it */
    g_lost_count = 0;
    g_base = E_CREEP_SPEED;

    LOG("CREEP from %dmm to %dmm\r\n", (int)odo, (int)g_creep_stop_odo_mm);
}

/* True once the car is close enough to E that a lost line means "the bay
   mouth". Anchored to J3 when it was seen (a physical point on the track, it
   does not move with the start position); the absolute E_CREEP_FROM_MM is only
   the fallback for a start that is already past the junction. */
static u8 Task_NearBay(s32 odo)
{
    if (g_j_seen)
    {
        return (odo >= g_j_odo_mm + E_J_TO_CREEP_MM) ? 1 : 0;
    }
    return (odo >= E_CREEP_FROM_MM) ? 1 : 0;
}

/* Mileage ceiling for the over-mileage guard, same anchoring idea. */
static s32 Task_MileCeiling(void)
{
    if (g_j_seen)
    {
        return g_j_odo_mm + E_J_EMAX_MM;
    }
    return E_MAX_MM;
}

/* 5ms tick, called from TIM1 after the odometer update. Decides the phase
   changes; the only bridge access it makes is the short brake inside
   Task_RequestStop (M4). */
static void Task_Tick(void)
{
    s32 odo;
    u8  black;

    if (!g_task_active)
    {
        return;
    }

    odo = Task_OdoMm();

    if (++g_task_ticks >= TASK_TIMEOUT_TICKS)
    {
        Task_RequestStop(TASK_TIMEOUT);
        return;
    }

    /* E approach: the bay mouth is where the line ends, so a short loss here
       already means "at the mouth". Hold still, then creep in. "Here" is
       anchored to J3 when it was seen (Task_NearBay), so the trigger does not
       move with the start position. This must run before the 2000ms branch
       below and before the over-mileage guard. */
    if (g_task_phase == TASK_FOLLOW
        && g_lost_count > LINE_TICKS(E_CREEP_LOST_MS)
        && Task_NearBay(odo))
    {
        Task_StartCreep(odo);
        return;
    }

    /* The line has been gone longer than the original firmware's own stop
       threshold (1.2s): it will not come back by itself, so park and prompt
       now instead of sitting silent until the 45s timeout. Gated on 300mm so
       the start marker line, which is under the probes at power-on, cannot
       trip it. */
    if (g_task_phase == TASK_FOLLOW && odo >= 300 && g_lost_count > LINE_LOST_STOP)
    {
        /* Near E this is "the line ended at the bay mouth", not a fault:
           finish the approach with a short straight creep instead of parking
           wherever the line ran out. Further back it is a real loss. */
        if (Task_NearBay(odo))
        {
            Task_StartCreep(odo);
            return;
        }
        Task_RequestStop(TASK_ABORT);
        return;
    }

    if (odo < START_MASK_MM)
    {
        /* The S marker line can be under the probes at power-on. Mask by
           DISTANCE, not by time: the start line is passed after a fixed
           distance whatever the battery voltage is. */
        g_black_hits = 0;
    }
    else
    {
        black = Black_Count(g_line);
        g_black_now = black;

        if (black >= J_BLACK_MIN)
        {
            if (g_black_hits < 200) g_black_hits++;
        }
        else
        {
            g_black_hits = 0;
        }

        /* J3 cross-check. Only inside the mileage window, only until it has
           been seen once, and NEVER a stop trigger: at J3 the car still has
           E_J_TO_STOP_MM to go. Instead it re-anchors the stop target, which
           is what cancels a rides-height / wheel-diameter odometer error
           accumulated over the 4m run. */
        if (!g_j_seen && g_black_hits >= J_HITS_NEEDED
            && odo >= E_J_SEARCH_LO && odo <= E_J_SEARCH_HI)
        {
            g_j_seen = 1;
            g_j_odo_mm = odo;
            if (g_task_phase == TASK_STRAIGHT)
            {
                Task_SetStopOdo(odo + E_J_TO_STOP_MM - E_BRAKE_LEAD_MM);
            }
            LOG("J3 at %dmm\r\n", (int)odo);
        }
    }

    if (g_task_phase == TASK_FOLLOW)
    {
        if (E_CUT_ENABLE && odo >= E_CUT_MM)
        {
            /* Cut point: the nose already points along the E niche axis, so
               stop correcting and lock both wheels equal. From here the
               lost-line branch of TIM4/TIM1 must not be allowed to stop the
               car (it would park it half outside E). */
            g_cut_done = 1;
            g_cut_odo_mm = odo;
            Task_SetStopOdo(odo + E_RUN_MM - E_BRAKE_LEAD_MM);
            g_task_phase = TASK_STRAIGHT;
            LOG("CUT at %dmm stop at %dmm\r\n", (int)odo, (int)g_stop_odo_mm);
        }
    }
    else if (g_task_phase == TASK_STRAIGHT)
    {
        if (odo >= g_stop_odo_mm)
        {
            Task_RequestStop(TASK_DONE);
        }
    }

    /* Creep: hold still for the hold window, then drive the short run and
       declare DONE. Deliberately ahead of the over-mileage guard: a creep
       that ends at E_MAX_MM must still report DONE, not EMAX. */
    if (g_task_phase == TASK_CREEP)
    {
        if (g_creep_ticks < E_CREEP_HOLD_TICKS)
        {
            g_creep_ticks++;
        }
        else if (odo >= g_creep_stop_odo_mm)
        {
            Task_RequestStop(TASK_DONE);
        }
        return;
    }

    /* Safety net, deliberately after the arrival test above: if it ran first,
       one big odometer jump in the last tick (an encoder glitch, or a stop
       point clamped to E_MAX_MM) would report OVERMILE - a different LED
       pattern, 1-2mm further on - instead of DONE. It uses >= and only the
       running phases, so DONE always wins a tie in the same tick; the limit
       only catches a target that was never reached. */
    if ((g_task_phase == TASK_FOLLOW || g_task_phase == TASK_STRAIGHT)
        && odo >= Task_MileCeiling())
    {
        /* Hitting the ceiling while still following near E means the mouth
           was missed by the lost-line detector (the 2026-12-07 run ended as
           EMAX, 5 fast blinks never came). Creep in instead of faulting. */
        if (g_task_phase == TASK_FOLLOW && Task_NearBay(odo))
        {
            Task_StartCreep(odo);
            return;
        }
        Task_RequestStop(TASK_OVERMILE);
    }
}

/* Park the car for good and give the light prompt. The rules require a
   sound or light signal; this board has no buzzer, so the PA1 red LED is
   used: 5 fast blinks then steady ON for "arrived", 3 slow blinks for
   every fault. Blocking is fine here - the car is being stopped anyway.
   The short brake was already applied inside the interrupt (M4); this just
   keeps it on for another 120ms and then hands the bridge to Motor_Hold,
   which leaves it in the same short-brake state for good. No Motor_Stop()
   in between: that would open the short for a few microseconds and let the
   axle turn freely right at the moment we are trying to freeze it. */
static void Task_Park(void)
{
    u8 i;

    g_task_stop_req = 0;

    Motor_Brake(MOTOR_A);
    Motor_Brake(MOTOR_B);
    delay_ms(120);
    Motor_Hold();

    g_task_led_hold = 1;

    if (g_task_phase == TASK_DONE)
    {
        for (i = 0; i < 5; i++)
        {
            GPIO_SetBits(GPIOA, GPIO_Pin_1);
            delay_ms(80);
            GPIO_ResetBits(GPIOA, GPIO_Pin_1);
            delay_ms(80);
        }
        GPIO_SetBits(GPIOA, GPIO_Pin_1);
    }
    else
    {
        for (i = 0; i < 3; i++)
        {
            GPIO_SetBits(GPIOA, GPIO_Pin_1);
            delay_ms(300);
            GPIO_ResetBits(GPIOA, GPIO_Pin_1);
            delay_ms(300);
        }
        GPIO_ResetBits(GPIOA, GPIO_Pin_1);
    }

    LOG("TASK PARKED phase=%d odo=%dmm j=%d\r\n",
        g_task_phase, (int)Task_OdoMm(), g_j_seen);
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

/* TIM4: the 500us line-sampling tick (2kHz). Lower preemption priority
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

/* 拐点软化（LINE_KNEE_ERR / LINE_KNEE_DIV）：误差超过一个探头槽后增益减半，
   防止最外侧探头一压线就把方向甩满。正常循迹和下面的丢线外推共用这一个函数，
   保证"滑行时按记忆跑的还是同一条控制律"，两处不会各调各的。 */
static int Line_Knee(int e10)
{
    if (e10 > LINE_KNEE_ERR)
    {
        return LINE_KNEE_ERR + (e10 - LINE_KNEE_ERR) / LINE_KNEE_DIV;
    }
    if (e10 < -LINE_KNEE_ERR)
    {
        return -LINE_KNEE_ERR + (e10 + LINE_KNEE_ERR) / LINE_KNEE_DIV;
    }
    return e10;
}

/* 进速度环前的目标钳位（LINE_TARGET_MAX）：上限防增量式 PI 顶着限幅积分，
   下限防负目标让轮子反转。正常循迹算出来的目标永远在 0…base 之间，这层
   只是给"改标定 / 改 base / 以后接别的上层"兜底，不改变现有手感。 */
static int Line_ClampTarget(int t)
{
    if (t > LINE_TARGET_MAX) return LINE_TARGET_MAX;
    if (t < 0) return 0;
    return t;
}

/* ---- 软量化：把开关量探头变成“黑覆盖率” --------------------------------
   五路探头是比较器输出，只有 0/1，线压在两个探头中间时误差只能取整槽
   （10 个单位），那一段就是“没信息”。这里每 500us 采一次，用一阶 IIR
   统计每路的黑占比 c_i（0..256）：线正好压在探头边缘时比较器会随光照
   和噪声来回翻，占比就给出 0~100% 的连续覆盖度，误差于是能取到两槽之间
   的中间值（例如左右各压 50% 时得到 5 而不是 0 或 10）。
   干净的 0/1 输入只在边缘处才有增益，这正是要补的那一段。
   QTR_SOFT = 0 可退回原来的“命中数取整”。 */
#define QTR_SOFT          1
#define QTR_SOFT_SHIFT    3     /* IIR 时间常数 = 2^3 拍 = 0.8ms @10kHz */

static volatile s16 g_qtr_c[SENSOR_CH];

static void Qtr_Soft_Update(u8 black)
{
    int i;
    s16 c;

    for (i = 0; i < SENSOR_CH; i++)
    {
        c = g_qtr_c[i];
        c -= (s16)(c >> QTR_SOFT_SHIFT);          /* 衰减 */
        if (black & (1 << i))
        {
            c += (s16)(256 >> QTR_SOFT_SHIFT);    /* 见黑就加分 */
        }
        if (c > 256) c = 256;
        g_qtr_c[i] = c;
    }
}

/* 检测置信度过滤（见 LINE_CONF_* 宏）。输入原始黑位掩码，返回"可信"的
   黑位掩码，并把本拍置信度写进 g_line_conf。
   - 只对最外侧两路（X1/X2、X7/X8）做孤立判定，X3~X6 原样放行；
   - 中间有黑时，孤立远端直接剔除（-40）；
   - 中间无黑、孤立远端单独出现且上一拍误差很小：先要连续
     LINE_EDGE_CONFIRM_TICKS 拍确认，确认前返回低置信度，由调用方保持上一拍输出。 */
static u8 Line_Confidence(u8 black)
{
    u8 inner = (u8)(black & 0x3Cu);   /* X3~X6：线在中间的证据 */
    u8 drop = 0;
    u8 i;
    u8 n = 0;

    /* 对照实验：LINE_CONF_ENABLE = 0 时整段过滤旁路——掩码原样返回、置信度恒 100，
       用来对比"有过滤/无过滤"两种表现。 */
    if (!LINE_CONF_ENABLE)
    {
        g_line_conf = 100;
        return black;
    }

    for (i = 0; i < SENSOR_CH; i++)
    {
        if (black & (1 << i))
        {
            n++;
            if (g_edge_cnt[i] < 60000) g_edge_cnt[i]++;
        }
        else
        {
            g_edge_cnt[i] = 0;
        }
    }

    /* 孤立 = 自己黑，且左右相邻两路都白（最外侧只有一侧邻居） */
    if ((black & 0x01) && !(black & 0x02)) drop |= 0x01;
    if ((black & 0x02) && !(black & 0x01) && !(black & 0x04)) drop |= 0x02;
    if ((black & 0x40) && !(black & 0x20) && !(black & 0x80)) drop |= 0x40;
    if ((black & 0x80) && !(black & 0x40)) drop |= 0x80;

    if (n == 1 && drop && inner == 0)
    {
        /* 车正走直线时，最外侧孤零零报黑：先等它连续出现够久再信 */
        u8 bit = 0;

        for (i = 0; i < SENSOR_CH; i++)
        {
            if (black & (1 << i)) { bit = i; break; }
        }
        if (abs(g_last_line_error) <= 20 && g_edge_cnt[bit] < LINE_EDGE_CONFIRM_TICKS)
        {
            g_line_conf = LINE_CONF_EDGE_WAIT;
        }
        else
        {
            g_line_conf = 85;
        }
        return black;
    }

    if (drop && inner)
    {
        u8 keep = 0;
        u8 d;

        /* 外侧孤立但内侧有线：连续压线够久就是真弯，保留；只剔除刚冒头的毛刺 */
        for (d = 0; d < SENSOR_CH; d++)
        {
            if ((drop & (1u << d)) && g_edge_cnt[d] >= LINE_EDGE_CONFIRM_TICKS)
            {
                keep |= (u8)(1u << d);
            }
        }
        black &= (u8)~(drop & (u8)~keep);
        g_line_conf = keep ? LINE_CONF_EDGE_KEEP : (u8)(100 - LINE_CONF_EDGE_DROP);
        return black;
    }

    g_line_conf = (n <= 1) ? 85 : 100;
    return black;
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
    int err_filt10;
    int steer10;
    int trend10;
    int corr;
    int corr_smooth;
    int pred;
    u8 has_pred;

    if (LINE_REVERSE)
    {
        s = Reverse8(s);
    }

    black = Line_BlackBits(s);
    /* 置信度过滤：孤立的最外侧误判在这里被剔除或降级（见 Line_Confidence）。
       置信度不足的采样不当作真实值用，保持上一拍的输出。 */
    black = Line_Confidence(black);
    if (g_line_conf < LINE_CONF_MIN)
    {
        *speed = g_speed;
        *turn100 = g_turn100;
        *err_out = g_last_line_error;
        *lost = 0;
        return;
    }
    /* 8 路时中心在 3 和 4 之间，所以用"半槽"单位求和：权重 2i-7 = -7..+7，
       一个槽 = 2，最后 /(2*count) 换算回 10 单位/槽。
       5 路时同样的式子给 -2..+2、一个槽 = 1，换算回 10 单位/槽。 */
    for (i = 0; i < SENSOR_CH; i++)
    {
        if (black & (1 << i))
        {
            sum += (2 * i - (SENSOR_CH - 1));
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

            /* 这次是直线丢线还是弯道丢线：舵量在中间、误差不超过一个槽，
               说明刚才在走直线。直线丢线走"直行 + 左右各摆一次"。 */
            g_lost_straight = (u8)((abs(g_last_turn100 - 100) <= LOST_STRAIGHT_TURN) &&
                                   (abs(g_mem_e_last) <= LOST_STRAIGHT_ERR));
            g_lost_dir = (s8)((g_mem_e_last > 0) ? -1 : 1);
        }

        /* Where the remembered route should be by now: the last known
           error plus the drift that route was showing, extended over the
           distance driven since the line vanished. Clamped, because an
           extrapolation that far past the last sample is already a guess. */
        has_pred = 0;
        pred = 0;
        if (g_lost_mem && g_lost_count < LINE_MEM_TICKS)
        {
            pred = (int)g_mem_e_last +
                   (int)(((s32)g_mem_slope * (g_path_S - g_mem_S_lost)) >> 8);
            if (pred > LINE_MEM_MAX_ERR)  pred = LINE_MEM_MAX_ERR;
            if (pred < -LINE_MEM_MAX_ERR) pred = -LINE_MEM_MAX_ERR;
            has_pred = 1;
        }

        /* Coast for LINE_HOLD_TICKS, then follow the remembered route
           back, then give up and stop.

           改动（2026-12-04）：滑行段不再"冻结方向盘"。原来这 500ms 里保持
           丢线那一瞬的 turn100，可车头相对黑线的夹角一直在变：弯道里线继续
           转，冻结的舵角等于直行。0.21m/s 下 500ms 就是 10.5cm 盲走——出弯
           冲出去、弯里丢线后再也压不回线，两个老问题都出在这 10cm 上。
           现在滑行段直接把记忆曲线外推出的误差喂进同一个控制律（同一个
           Line_Knee 拐点 + g_line_kp），速度仍保持最后有效值；只有在记忆
           还没建立（样本不足 PATH_MIN_DS）或斜率恰好为 0（确实是直线）时，
           才退回原来"保持最后舵角"的做法——直线时两者本来就等价。
           LINE_COAST_EXTRAP = 1 时整段退回 6f247d3 的冻结舵角（基线兼容）。 */
        if (g_lost_straight)
        {
            /* 直线丢线：先按记忆直行一段时间，再左右各摆一次找线，
               两个方向都没压到线就停——不要一直直走着"丢线"下去。 */
            if (g_lost_count < LINE_TICKS(LOST_STRAIGHT_GO_MS))
            {
                *speed = LOST_COAST_SPEED;
                *turn100 = 100;
            }
            else if (g_lost_count < LINE_TICKS(LOST_STRAIGHT_GO_MS + LOST_SWING_MS))
            {
                *speed = LOST_SWING_SPEED;
                *turn100 = 100 + g_lost_dir * LOST_SWING_TURN;
            }
            else if (g_lost_count < LINE_TICKS(LOST_STRAIGHT_GO_MS + 2 * LOST_SWING_MS))
            {
                *speed = LOST_SWING_SPEED;
                *turn100 = 100 - g_lost_dir * LOST_SWING_TURN;
            }
            else
            {
                *speed = 0;
                *turn100 = 100;
            }
        }
        else if (g_lost_count < LINE_HOLD_TICKS)
        {
            *speed = LOST_CURVE_SPEED;
#if LINE_COAST_EXTRAP
            /* 基线兼容（LINE_COAST_EXTRAP = 1）：6f247d3 的做法——保持丢线
               那一瞬的舵角。直线时两种写法本来就等价（斜率 0 时下面那个
               分支也是取 g_last_turn100），差别只在弯道丢线后的这 10cm。 */
            *turn100 = g_last_turn100;
#else
            if (has_pred && g_mem_slope != 0)
            {
                *turn100 = 100 - (g_line_kp * Line_Knee(pred)) / 10;
            }
            else
            {
                *turn100 = g_last_turn100;
            }
#endif
        }
        else if (has_pred)
        {
            /* 记忆回切段：速度降到 LINE_MEM_SPEED，舵量改用更保守的
               LINE_MEM_KP——外推得越远越不可信，增益要收。 */
            *speed = LINE_MEM_SPEED;
            *turn100 = 100 - (LINE_MEM_KP * Line_Knee(pred)) / 10;
        }
        else
        {
            /* The route memory says the line should be here and it is
               not: stop instead of driving blind. */
            *speed = 0;
            *turn100 = 100;
        }

        /* 丢线期间限制舵量：车已经偏出线外，满舵只会把它甩得更远。 */
        if (*turn100 > 100 + LINE_LOST_TURN_LIM) *turn100 = 100 + LINE_LOST_TURN_LIM;
        if (*turn100 < 100 - LINE_LOST_TURN_LIM) *turn100 = 100 - LINE_LOST_TURN_LIM;

        if (*turn100 < LINE_TURN_MIN) *turn100 = LINE_TURN_MIN;
        if (*turn100 > LINE_TURN_MAX) *turn100 = LINE_TURN_MAX;
        return;
    }

    *lost = 0;
    /* Keep one decimal of resolution. Two adjacent sensors straddling the
       line used to collapse to error 0 ("dead centre"), so the car got no
       correction for half a slot of drift. */
    if (QTR_SOFT)
    {
        /* 覆盖率加权质心：e10 = 10 * Σ(i-2)*c_i / Σc_i。
           两位各压一半时得到中间值，而不是整槽跳变。 */
        s32 num = 0;
        s32 den = 0;

        for (i = 0; i < SENSOR_CH; i++)
        {
            num += (s32)(2 * i - (SENSOR_CH - 1)) * g_qtr_c[i];
            den += g_qtr_c[i];
        }
        if (den > 0)
        {
            if (num >= 0) error10 = (int)((num * 5 + den / 2) / den);
            else          error10 = (int)((num * 5 - den / 2) / den);
        }
        else
        {
            error10 = (sum * 5) / count;   /* 窗口里没有黑：退回整槽 */
        }
    }
    else
    {
        error10 = (sum * 5) / count;
    }

    /* 一阶低通（见 LINE_ERR_FILT_DIV）：数字探头卡在两档中间时读数会来回跳
       一个整槽，控制律却只在每 5ms 那一刻取一次瞬时值，于是直线上左右轮目标
       在 8/8 和 6/9 之间蹦，车就抖。状态用 Q8 存，小于 1/256 的差值也不会被
       整数除法抹成 0；输出用 /256 而不是 >>8，负数才会向零取整，不会在 -5
       附近多偏半格。滤波只作用于转向，*speed 仍按 raw error10 算（当前
       LINE_CORNER_DROP=0，等于不减速）。 */
    g_err_filt_q8 += (((s32)error10 << 8) - g_err_filt_q8) / LINE_ERR_FILT_DIV;
    err_filt10 = (int)(g_err_filt_q8 / 256);

    error = err_filt10 / 10;
    *err_out = error;
    g_line_error10 = err_filt10;   /* route memory stores the fine value */

    /* Steering lives entirely in the wheel differential: two probe slots of
       error swing turn100 from 0 to 200, i.e. the inner wheel stops and the
       outer one runs at twice the mean. The forward part is throttled once
       the turn command is known (see LINE_CORNER_DROP below). */

    /* Half gain beyond one probe slot (see LINE_KNEE_ERR): the two outer
       sensors no longer slam the wheels to a full differential. 曲线软化
       与丢线外推共用 Line_Knee()，两处是同一条控制律。 */
    steer10 = Line_Knee(err_filt10);

    /* Damping. Only near the centre: at one probe slot or more the P term
       is already saturating and a lead would just add overshoot. */
    if (err_filt10 <= LINE_TREND_GATE && err_filt10 >= -LINE_TREND_GATE)
    {
        trend10 = (int)(((s32)g_trend_slope * LINE_TREND_LOOKAHEAD) >> 8);
        if (trend10 > LINE_TREND_MAX)  trend10 = LINE_TREND_MAX;
        if (trend10 < -LINE_TREND_MAX) trend10 = -LINE_TREND_MAX;
        steer10 += trend10;
    }

    *turn100 = 100 - (g_line_kp * steer10) / 10;

    if (*turn100 < LINE_TURN_MIN) *turn100 = LINE_TURN_MIN;
    if (*turn100 > LINE_TURN_MAX) *turn100 = LINE_TURN_MAX;

    /* 中间几路同时压线 = 车基本骑在线上。这时如果还按记忆斜率/趋势前馈
       继续拧，反而会把车往弯里带；直接走直线，等线偏到边上再交给正常
       比例控制。开关见 LINE_MID3_STRAIGHT。
       但"宽黑"不是骑线，是线在车底下急转：8 路模块在急弯顶点会一次压黑
       6~8 路，若这时还强制直行，车就直着穿出弯道（实测外圈那个急弯直接
       走了直线出去）。所以只在黑块不宽时走直线；宽黑交给质心判方向——
       压黑更宽的那一侧就是线拐过去的方向。 */
    if (LINE_MID3_STRAIGHT && (black & 0x3C) == 0x3C && count <= 4)   /* 8 路时的中间四路 */
    {
        *turn100 = 100;
        g_recover_left = 0;   /* 不再从丢线时的舵量慢慢放回 */
        g_pulse_phase = 0;    /* 斩波也从头开始，别停在直行相位之外 */
    }

    /* 转弯越大、前进分量越小：按实际舵量 |turn100-100| 成比例削减。
       LINE_CORNER_DROP 是"满舵(corr=100)时前进分量再降百分之多少"，
       100 表示满舵时前进分量归零。用舵量而不是原始误差，是因为拐点
       软化之后舵量会饱和——误差从 15 涨到 20，转向不再变大，按误差
       扣速度会把最外圈扣得比实际转向更狠。+5000 是四舍五入到整数
       计数，否则 base=6 时连一个计数都扣不掉。 */
    corr = abs(*turn100 - 100);
    if (corr < LINE_CORNER_MIN)
    {
        corr = 0;   /* half a probe slot or less: keep the speed constant */
    }

    /* 平滑 + 滞回：直线上舵量是"交替大"（摆动），弯道里是"持续大"。
       拿瞬时值降速会把直线的小摆动变成速度脉动，反过来又激励摆动。 */
    g_corr_filt_q4 += (((s32)corr << 4) - g_corr_filt_q4) / LINE_CORNER_FILT_DIV;
    corr_smooth = (int)(g_corr_filt_q4 >> 4);
    if (!g_corner_on && corr_smooth >= LINE_CORNER_ON)
    {
        g_corner_on = 1;
    }
    else if (g_corner_on && corr_smooth <= LINE_CORNER_OFF)
    {
        g_corner_on = 0;
    }
    if (!g_corner_on)
    {
        corr_smooth = 0;   /* 直线：完全不降速 */
    }

    *speed = g_base - (g_base * corr_smooth * LINE_CORNER_DROP + 5000) / 10000;
    if (*speed < 1)
    {
        *speed = 1;   /* never less than one count, otherwise the turn dies */
    }
    if (*speed < 0) *speed = 0;

    /* Remember the last valid target for the line-lost coast window: the
       smooth value, not the chopped one, so the coast keeps the steering
       intent instead of whatever half of the pulse happened to be last. */
    g_last_speed = *speed;
    g_last_turn100 = *turn100;

    /* Chopped steering: turn a while, run straight a while. The outer
       probes used to bypass the chop (continuous full authority) because
       the car is already at the edge; on the track that read as a sudden
       yank the moment an outer probe touched the line. Now every lane
       goes through the same chop, so the edge keeps the same 7/4 peak but
       averages 2/3 of it. */
    if (LINE_PULSE_STRAIGHT_MS > 0 && abs(*turn100 - 100) >= LINE_CHOP_MIN)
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

    /* 回到线上后的平滑归位（LINE_RECOVER_MS）：从丢线期间的舵量线性
       过渡到实时值，避免重见线那一下把方向盘"啪"地掰回来。 */
    if (g_recover_left > 0)
    {
        int span = (int)LINE_TICKS(LINE_RECOVER_MS);

        if (span < 1) span = 1;
        *turn100 = g_recover_turn +
                   ((*turn100 - g_recover_turn) * (span - (int)g_recover_left)) / span;
        g_recover_left--;
    }
}

/* 500us tick (2kHz): sample the eight probes and run the whole steering
   decision. Only eight GPIO reads and a handful of integer ops, so 2kHz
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
        {
            /* 软量化要在控制律之前更新：这一拍的黑覆盖率也参与本次误差计算 */
            u8 rb = g_line;

            if (LINE_REVERSE) rb = Reverse8(rb);
            Qtr_Soft_Update(Line_BlackBits(rb));
        }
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
                   cycle from its turn phase. Arm the ramp that eases the
                   steering back from wherever the lost branch left it. */
                g_recover_turn = g_turn100;
                g_recover_left = (u16)LINE_TICKS(LINE_RECOVER_MS);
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
    int odoA;
    int odoB;
    u8 force_straight = 0;

    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);

        g_encA = Encoder_Read_A_SW();
        g_encB = Encoder_Read_TIM3();

        /* H3: the odometer must see the UNSCALED counts. SPD_SCALE_A/B is a
           wheel-speed balancing knob (the calibration text at the top of the
           file tells you to move it by a few percent); if the distance took
           the scaled value, balancing 3% on one wheel would skew the route
           length by 1.5% = 67mm over 4.5m, which is half of E's fore/aft
           room. Snapshot the raw pair before the scaling below touches it. */
        odoA = g_encA;
        odoB = g_encB;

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

        /* Task odometer: signed, so a wheel pushed backwards subtracts.
           Kept separate from g_path_S, which is reset by the route memory
           and must stay in its own 16-bit-friendly range.
           M2: accumulate the raw SUM, never (A+B)/2 - the division truncates
           toward zero and loses ~0.25 count per tick (~29mm over the course)
           whenever one wheel reads odd and the other even. ODO_MM() divides
           by 2000 at the end instead. ODO_SIGN is the B4 direction switch. */
        g_odo_counts += ODO_SIGN * ((s32)odoA + (s32)odoB);

        /* Advance the S->E task: cut point, straight-run end, 45s, the
           mileage ceiling and the J3 cross-check. */
        Task_Tick();

        speed = g_speed;
        turn100 = g_turn100;

        /* Start / straight-run assist. Until START_MASK_MM the S marker line
           may be under the probes, and after the cut point the line is
           deliberately not followed any more: in both cases drive both
           wheels at the same speed and ignore whatever TIM4 decided.
           This replaces the old 300ms START_STRAIGHT_TICKS assist, which
           only hid the start line for a time that changes with the battery. */
        /* Slew limit: same maximum authority, spread over a few ticks
           instead of one, so the exit of a bend does not slam the
           differential to full lock. */
        if (turn100 > g_turn_applied + LINE_TURN_SLEW)
        {
            turn100 = g_turn_applied + LINE_TURN_SLEW;
        }
        if (turn100 < g_turn_applied - LINE_TURN_SLEW)
        {
            turn100 = g_turn_applied - LINE_TURN_SLEW;
        }
        g_turn_applied = turn100;

        if (g_task_active)
        {
            if (g_task_phase == TASK_STRAIGHT)
            {
                speed = g_base;
                turn100 = 100;
                force_straight = 1;
            }
            else if (g_task_phase == TASK_CREEP)
            {
                speed = g_base;
                turn100 = 100;
                force_straight = 1;
            }
            else if (g_task_phase == TASK_FOLLOW && Task_OdoMm() < START_MASK_MM)
            {
                speed = g_base;
                turn100 = 100;
                force_straight = 1;
            }
        }

#if MOTOR_TEST
        /* Bench test: ignore the line sensor, drive both wheels forward. */
        pidA.target = g_base;
        pidB.target = g_base;
        g_outA = SpeedPID_Update(&pidA, g_encA);
        g_outB = SpeedPID_Update(&pidB, g_encB);
#else
        if (force_straight)
        {
            if (g_task_phase == TASK_CREEP && g_creep_ticks < E_CREEP_HOLD_TICKS)
            {
                /* The car has just been stopped at the E mouth; the creep is
                   a separate manoeuvre, so it really stands still first. */
                pidA.target = 0;
                pidB.target = 0;
            }
            else
            {
                pidA.target = Line_ClampTarget(g_base);
                pidB.target = Line_ClampTarget(g_base);
            }
            g_outA = SpeedPID_Update(&pidA, g_encA);
            g_outB = SpeedPID_Update(&pidB, g_encB);
        }
        else if (g_base == 0 || g_lost_count > LINE_LOST_STOP)
        {
            pidA.target = 0;
            pidB.target = 0;
            g_tgt_acc_a = 0;
            g_tgt_acc_b = 0;
            g_outA = SpeedPID_Update(&pidA, g_encA);
            g_outB = SpeedPID_Update(&pidB, g_encB);
        }
        else
        {
            int ta;
            int tb;
            int vmean;
            int diff;
            int tleft;
            int tright;
            int dhalf;

            /* 差速用基速算，不跟着降速一起缩——这是"越靠外圈，转得越猛、
               前进越少"的关键：speed 已经被 LINE_CORNER_DROP 压过低，如果
               再拿它算差速，内轮一减速差速也一起没了。turn100 偏离 100 多少，
               差速就从基速里拿多少（满偏 42 → 差速 6 个计数，内轮可以停）。 */
            vmean = speed;
            diff  = (g_base * (turn100 - 100) * 18) / 1000;
            /* 半差速四舍五入：diff/2 直接整除会把 ±1 的差速截成 0，
               小误差时就没有修正了。 */
            dhalf = (diff >= 0) ? (diff + 1) / 2 : (diff - 1) / 2;
            tleft = vmean - dhalf;
            tright = vmean + dhalf;
            if (tleft < 0) tleft = 0;
            if (tright < 0) tright = 0;

            /* Q4 accumulate, then take the integer part and keep the rest. */
            g_tgt_acc_a += tleft * 16;
            g_tgt_acc_b += tright * 16;

            ta = g_tgt_acc_a / 16;
            tb = g_tgt_acc_b / 16;
            g_tgt_acc_a -= ta * 16;
            g_tgt_acc_b -= tb * 16;

            left_target  = Line_ClampTarget(ta);
            right_target = Line_ClampTarget(tb);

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

        /* From TASK_BRAKE onwards the main loop owns the bridge: Task_Park
           puts 7199 into the compare registers for the short brake and then
           hands the pins back to GPIO in Motor_Hold. Writing Motor_Set here
           would overwrite that compare value with 0 and release the brake. */
        if (g_task_phase < TASK_BRAKE)
        {
            Motor_Set(MOTOR_A, g_outA);
            Motor_Set(MOTOR_B, g_outB);
        }
    }
}

static void ToggleRun(void)
{
    if (g_task_active)
    {
        /* Key pressed while running: abort. It goes through the same
           brake/hold/prompt path as an automatic stop, so the car never
           coasts off the field. */
        Task_RequestStop(TASK_ABORT);
    }
    else
    {
        /* Key pressed while parked or at power-on: start the S->E run. */
        Task_Start();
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

/* ---- OLED task page helpers ------------------------------------------
   Four fixed 16-character lines: every field is padded with blanks to its
   full width, so a shorter value can never leave the tail of the previous,
   longer value on the screen (OLED_ShowString only writes what it is given). */
static void Disp_Blank(char *b)
{
    u8 i;

    for (i = 0; i < 16; i++)
    {
        b[i] = ' ';
    }
    b[16] = '\0';
}

static void Disp_Text(char *b, u8 col, const char *s)
{
    while (*s != '\0' && col <= 16)
    {
        b[col - 1] = *s;
        s++;
        col++;
    }
}

/* Right-aligned decimal inside a fixed-width field starting at col. */
static void Disp_Num(char *b, u8 col, s32 v, u8 width)
{
    char tmp[12];
    u8 n = 0;
    u8 i;
    u8 neg = 0;

    if (v < 0)
    {
        neg = 1;
        v = -v;
    }

    do
    {
        tmp[n] = (char)('0' + (v % 10));
        v /= 10;
        n++;
    } while (v != 0 && n < 10);

    for (i = 0; i < width; i++)
    {
        char c;

        if (i < n)              c = tmp[i];        /* i-th digit from the right */
        else if (i == n && neg) c = '-';
        else                    c = ' ';
        b[col - 1 + (width - 1 - i)] = c;
    }
}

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
    LOG("Line: PB5/PB12/PA8/PB13/PB14/PA9/PA10/PA11 (8ch)\r\n");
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

        /* A task stop (arrived / timeout / over-mileage / abort) is
           requested from the 5ms interrupt; the blocking brake, hold and
           light prompt run here. */
        if (g_task_stop_req)
        {
            Task_Park();
        }

#if USE_SERIAL_CMD
        if (USART_RX_STA & 0x8000)
        {
            HandleCommand();
        }
#endif

#if USE_SERIAL
        /* Print the 8 line-sensor bits and PID state every 100ms.
           b0..b7 correspond to X1..X8; black = 0, white = 1. */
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

        /* OLED page, refreshed every 100ms. The task page (default) is four
           fixed 16-character lines so a value can never leave stale digits
           behind it. Line 1 phase + run state, line 2 odometer/J3/cut,
           line 3 probes/black count/error, line 4 raw counts + turn100. */
        if (++oled_div >= 10)
        {
            oled_div = 0;

#if ENC_A_DEBUG
            /* Temporary page: A/B speeds, raw PB0/PB1, per-channel edges. */
            OLED_ShowString(1, 1, "L:");
            OLED_ShowHexNum(1, 4, g_line, 2);
            OLED_ShowLineBits(g_line);
            OLED_ShowString(1, 12, "S");
            OLED_ShowSignedNum(1, 13, g_lost_mem ? g_mem_slope : g_trend_slope, 4);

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
            {
                char l1[17];
                char l2[17];
                char l3[17];
                char l4[17];
                u8 i;

                Disp_Blank(l1);
                Disp_Blank(l2);
                Disp_Blank(l3);
                Disp_Blank(l4);

                /* T:LINE RUN E-35 - phase, run state, line error /10 */
                Disp_Text(l1, 1, "T:");
                Disp_Text(l1, 3, Task_PhaseName(g_task_phase));
                Disp_Text(l1, 9, g_task_active ? "RUN "
                                 : (g_task_led_hold ? "HOLD" : "IDLE"));
                Disp_Text(l1, 13, "E");
                Disp_Num(l1, 14, g_line_error10, 3);

                /* D:4102 S:4459  (current odometer, planned brake point) */
                Disp_Text(l2, 1, "D:");
                Disp_Num(l2, 3, Task_OdoMm(), 4);
                Disp_Text(l2, 7, " S:");
                Disp_Num(l2, 10, g_stop_odo_mm, 4);

                /* L:11111111 C100 (8 probe bits, confidence) */
                Disp_Text(l3, 1, "L:");
                for (i = 0; i < SENSOR_CH; i++)
                {
                    l3[2 + i] = (char)('0' + ((g_line >> i) & 1));
                }
                Disp_Text(l3, 11, " C");
                Disp_Num(l3, 13, g_line_conf, 3);

                /* A:76341 B:76312 (SA/SB totals: wheel-speed balancing and
                   the one-metre hand-push calibration both need these). */
                Disp_Text(l4, 1, "A:");
                Disp_Num(l4, 3, (s32)(g_encA_total % 100000), 5);
                Disp_Text(l4, 8, " B:");
                Disp_Num(l4, 11, (s32)(g_encB_total % 100000), 5);

                OLED_ShowString(1, 1, l1);
                OLED_ShowString(2, 1, l2);
                OLED_ShowString(3, 1, l3);
                OLED_ShowString(4, 1, l4);
            }
#endif
        }

        /* Heartbeat: fast while running, slow when idle. Task_Park owns PA1
           while the "arrived" / fault prompt is being shown. */
        if (!g_task_led_hold)
        {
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
        }

        delay_ms(10);
    }
}
