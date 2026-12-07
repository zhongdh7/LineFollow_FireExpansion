#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include <stdint.h>

enum
{
    LINE_SENSOR_COUNT = 8,
    LINE_ALL_WHITE = 0xFF,
    LINE_SAMPLE_HZ = 10000,
    LINE_PERIOD_MS = 5,
    LINE_WINDOW_SAMPLES = 50, /* Full 5ms control tick at 10kHz (zero discarded samples) */
    LINE_VOTE_BITS = 6,
    LINE_VOTE_MASK = 0x3F,
    LINE_SPEED_UNIT = 256,    /* Q8 encoder counts per control tick */
    LINE_MAX_BASE_COUNTS = 16,
    LINE_MAX_GAIN = 80,
    LINE_TRAJ_CAPACITY = 16,  /* Recent body-frame line points (~14cm history) */
    LINE_PRED_POINTS = 16     /* Extrapolated arc waypoints (~16.5cm ahead) */
};

#define LINE_VOTES_INCOMPLETE (~(uint64_t)0)

typedef struct
{
    uint8_t samples;
    uint8_t hits[LINE_SENSOR_COUNT];
} LineSampler;

typedef enum
{
    LINE_IDLE,
    LINE_TRACKING,
    LINE_GAP,
    LINE_SEARCHING,
    LINE_LOST,
    LINE_BAR_ALIGN,
    LINE_BAR_STRAIGHT,
    LINE_FINISHED
} LineState;

typedef struct
{
    uint8_t previous_mask;
    uint8_t wide_ticks;
    uint8_t edge_ticks[2];
    float edge_x[2];
    float edge_y[2];
    float yaw_error_rad;
    float distance_mm;
    uint16_t motion_ticks;
    uint8_t settled_ticks;
} Crossbar;

typedef struct
{
    LineState state;
    Crossbar bar;
    int speed_q8;
    int steer_q8;           /* Positive means turn right. */
    int position;           /* Filtered, normalized [-200..+200] across 8 probes. */
    int last_position;      /* Last unambiguous observation. */
    int lost_distance;      /* Encoder counts traveled since loss. */
    uint16_t lost_ticks;
    uint16_t stuck_edge_ticks; /* Consecutive identical lone outer-edge ticks. */
    uint8_t recent_hits;
    uint8_t position_valid;
    int8_t search_dir;      /* Last inferred turn direction (-1, 0, +1). */
    int8_t pos_trend;       /* Recent position motion direction (-1, 0, +1). */
    uint8_t edge_confirm;   /* 1 while guarding a weak outer-edge spike. */
    uint8_t straight_ticks; /* Consecutive near-center tracking ticks. */
    uint8_t fork_guard_ticks; /* Suppresses single-tick bridge jumps in fork zones. */
    int16_t last_steer_q8;  /* Last active steering for direction memory. */

    /* Body-frame odometry & quadratic-arc trajectory predictor (mm / rad). */
    float odom_ds_mm;
    float odom_dtheta_rad;
    uint8_t odom_valid;
    float traj_x[LINE_TRAJ_CAPACITY];
    float traj_y[LINE_TRAJ_CAPACITY];
    float traj_dist_since_push;
    uint8_t traj_count;
    uint8_t traj_head;
    float pred_x[LINE_PRED_POINTS];
    float pred_y[LINE_PRED_POINTS];
    float pred_curv;
    uint16_t pred_dir_ticks;
    uint16_t sweep_ticks;
    uint8_t pred_count;
    uint8_t pred_active;
    uint8_t pivot_active;
} LineFollow;

typedef struct
{
    int left_q8;
    int right_q8;
} LineTargets;

/* A complete 5ms window is eight 6-bit vote counts (0..63), leftmost in bits 0..5. */
void LineSampler_Reset(LineSampler *sampler);
void LineSampler_Sample(LineSampler *sampler, uint8_t raw_white);
uint64_t LineSampler_Take(LineSampler *sampler);
uint64_t LineSampler_Push(LineSampler *sampler, uint8_t raw_white);
void LineFollow_Reset(LineFollow *follow);
/* Optional per-tick wheel encoder odometry (left/right counts in this 5ms tick)
   for body-frame trajectory fitting & blind dead-reckoning prediction. */
void LineFollow_FeedOdometry(LineFollow *follow, int left_counts, int right_counts);
LineTargets LineFollow_Update(LineFollow *follow, uint64_t votes,
                              int base_counts, int gain, int travel_counts);

#endif
