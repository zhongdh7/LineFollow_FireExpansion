#include "line_follow.h"

#include <math.h>
#include <string.h>

static const float MM_PER_COUNT = 0.17f;
static const float TRACK_WIDTH_MM = 119.2f;
static const float SENSOR_AHEAD_MM = 115.0f;
static const float SENSOR_HALF_SPAN_MM = 35.0f; /* 3.5 * 10mm across 8 probes */
static const float BAR_DRIVE_MM = 420.0f;
static const float BAR_YAW_TOLERANCE_RAD = 0.025f;
static const float TRAJ_STEP_MM = 8.0f;
static const float PRED_STEP_MM = 11.0f;
static const float PRED_MIN_SPAN_MM = 32.0f;
static const float PRED_MAX_CURV = 1.0f / 85.0f; /* Clamp min radius to 85 mm */
static const float PRED_PIVOT_CURV = 1.0f / 145.0f;
static const float PRED_FF_GAIN = 0.85f;

enum
{
    MIN_BLACK_VOTES = 6,           /* >= 0.6ms of black inside full 5ms (50-sample) tick */
    SOFT_BLACK_VOTES = 2,          /* 0.2..0.5ms faint edge graze for search bias */
    EDGE_GUARD_MAX_HITS = 25,      /* Only guard brief (< 2.5ms) outer-edge spikes */
    EDGE_GUARD_MIN_STRAIGHT = 4,
    MID_POSITION = 75,
    EDGE_POSITION = 140,
    EDGE_GUARD_POS = 60,
    EDGE_GUARD_TRIGGER = 200,
    EDGE_GUARD_CAP = 100,
    STRAIGHT_POS_LIMIT = 30,
    WIDE_MIN_PROBES = 4,
    BAR_EDGE_MEMORY_TICKS = 800 / LINE_PERIOD_MS,
    BAR_ALIGN_LIMIT_TICKS = 3000 / LINE_PERIOD_MS,
    BAR_SETTLE_TICKS = 25 / LINE_PERIOD_MS,
    SPLIT_MIN_PROBES = 4,
    STRAIGHT_MAX_PROBES = 3,
    STRAIGHT_HOLD_TICKS = 14,
    FORK_GUARD_TICKS = 20,         /* 100ms bridge-jump protection across Y-fork splits */
    FORK_JUMP_THRESHOLD = 40,
    TREND_DEADBAND = 15,
    POSITION_FILTER_DIV = 2,
    D_OUTWARD_NUM = 1,
    D_OUTWARD_DEN = 2,
    D_RETURN_NUM = 1,
    D_RETURN_DEN = 1,
    SLOWDOWN_PER_PROBE = 28,
    MIN_TRACK_SPEED_PCT = 44,
    WIDE_SPEED_PERCENT = 65,
    SPLIT_SPEED_PERCENT = 70,
    GAP_SPEED_PERCENT = 60,
    PRED_SPEED_PERCENT = 50,
    PRED_EDGE_SPEED_PERCENT = 42,
    BLIND_SEARCH_SPEED_PERCENT = 55,
    CENTER_SEARCH_SPEED_PERCENT = 55,
    MID_SEARCH_SPEED_PERCENT = 52,
    SEARCH_SPEED_PERCENT = 40,
    EDGE_PIVOT_STEER_PCT = 115,
    PRED_PIVOT_TRIGGER = 180,
    PRED_FF_MAX_PCT = 55,
    MAX_STEER = LINE_SPEED_UNIT * 4,
    OUTER_CAP = 15 * LINE_SPEED_UNIT,
    STEER_IN_STEP = LINE_SPEED_UNIT / 6,   /* 42 Q8/tick: smooth turn-in */
    STEER_OUT_STEP = LINE_SPEED_UNIT / 2,  /* 128 Q8/tick: fast unwind to 0 */
    INNER_REVERSE_CAP = STEER_OUT_STEP,    /* Max 0.5 cnt/tick inner reverse in edge pivot */
    ACCEL_STEP = LINE_SPEED_UNIT / 12,     /* 21 Q8/tick: smooth straight accel */
    DECEL_STEP = LINE_SPEED_UNIT / 2,      /* 128 Q8/tick: fast brake into bends/gaps */
    GAP_TICKS = 25 / LINE_PERIOD_MS,
    RETURN_COAST_TICKS = 25 / LINE_PERIOD_MS,
    MID_BOOST_TICKS = 20 / LINE_PERIOD_MS,
    POS_HOLD_TICKS = 120 / LINE_PERIOD_MS,
    PRED_MIN_POINTS = 5,
    PRED_STUCK_EDGE_MAX_TICKS = 450 / LINE_PERIOD_MS,
    PRED_MAX_TICKS = 660 / LINE_PERIOD_MS,
    PRED_FF_DECAY_START_TICKS = 400 / LINE_PERIOD_MS,
    EDGE_FIRST_LEG_TICKS = 260 / LINE_PERIOD_MS,
    BLIND_FIRST_SWEEP_TICKS = 110 / LINE_PERIOD_MS,
    CENTER_FIRST_SWEEP_TICKS = 120 / LINE_PERIOD_MS,
    MID_FIRST_SWEEP_TICKS = 160 / LINE_PERIOD_MS,
    SWEEP_BASE_TICKS = 240 / LINE_PERIOD_MS,
    SWEEP_INC_TICKS = 60 / LINE_PERIOD_MS,
    SWEEP_MAX_TICKS = 450 / LINE_PERIOD_MS,
    SWEEP_RAMP_TICKS = 80 / LINE_PERIOD_MS,
    STUCK_EDGE_TICKS = 1600 / LINE_PERIOD_MS,
    /* Max allowed blind travel: 22 cm (~1300 counts @ 0.17 mm/count).
       Time backstops match 22 cm at nominal base = 8 (~90..110 mm/s),
       scaled inversely with clamp(base_counts, 4, 16). */
    CENTER_LOST_TICKS = 2200 / LINE_PERIOD_MS,
    EDGE_LOST_TICKS = 2400 / LINE_PERIOD_MS,
    CENTER_DISTANCE_LIMIT = 1300,
    EDGE_DISTANCE_LIMIT = 1300
};

typedef struct
{
    int position;
    int count;
    int soft_count;
    int groups;
    int best_hits;
    uint8_t strong_visible;
    uint8_t soft_visible;
    uint8_t is_split;
    uint8_t bar_mask;           /* Probes black for at least half the 5ms sample window. */
} LineReading;

static int clamp(int value, int low, int high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static float clampf(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

static float absf(float value)
{
    return value < 0.0f ? -value : value;
}

static int magnitude(int value)
{
    return value < 0 ? -value : value;
}

/* Pure-float Newton-Raphson 1/sqrt(x) for x >= 1.0f (no bit-hacks or <math.h>). */
static float inv_sqrtf(float x)
{
    float y;
    int k;

    if (x <= 0.0f) return 1.0f;
    y = 1.0f / (1.0f + 0.5f * (x - 1.0f));
    for (k = 0; k < 4; ++k)
    {
        y = y * (1.5f - 0.5f * x * y * y);
    }
    return y;
}

static int shape_position(int pos)
{
    int abs_pos = magnitude(pos);
    int shaped;

    if (abs_pos <= 100)
    {
        shaped = (abs_pos * 50 / 100) + (abs_pos * abs_pos / 225);
    }
    else
    {
        int over = abs_pos - 100;
        shaped = 94 + (over * 160 / 100) + (over * over / 33);
    }
    return pos < 0 ? -shaped : shaped;
}

void LineSampler_Reset(LineSampler *sampler)
{
    memset(sampler, 0, sizeof(*sampler));
}

void LineSampler_Sample(LineSampler *sampler, uint8_t raw_white)
{
    int probe;

    for (probe = 0; probe < LINE_SENSOR_COUNT; ++probe)
    {
        if (!(raw_white & (1u << probe)) && sampler->hits[probe] < LINE_VOTE_MASK)
        {
            ++sampler->hits[probe];
        }
    }
    if (sampler->samples < 255) ++sampler->samples;
}

uint64_t LineSampler_Take(LineSampler *sampler)
{
    uint64_t votes = 0;
    int probe;

    for (probe = 0; probe < LINE_SENSOR_COUNT; ++probe)
    {
        votes |= (uint64_t)(sampler->hits[probe] & LINE_VOTE_MASK) << (LINE_VOTE_BITS * probe);
        sampler->hits[probe] = 0;
    }
    sampler->samples = 0;
    return votes;
}

uint64_t LineSampler_Push(LineSampler *sampler, uint8_t raw_white)
{
    LineSampler_Sample(sampler, raw_white);
    if (sampler->samples < LINE_WINDOW_SAMPLES) return LINE_VOTES_INCOMPLETE;
    return LineSampler_Take(sampler);
}

void LineFollow_Reset(LineFollow *follow)
{
    memset(follow, 0, sizeof(*follow));
}

void LineFollow_FeedOdometry(LineFollow *follow, int left_counts, int right_counts)
{
    follow->odom_ds_mm = 0.5f * (float)(left_counts + right_counts) * MM_PER_COUNT;
    follow->odom_dtheta_rad = (float)(left_counts - right_counts) * MM_PER_COUNT / TRACK_WIDTH_MM;
    follow->odom_valid = 1;
}

/* Transform stored body-frame points by car motion (ds forward, dtheta right). */
static void transform_points(float *xs, float *ys, int count, float ds, float dtheta)
{
    float dt2 = dtheta * dtheta;
    float c = 1.0f - 0.5f * dt2;
    float s = dtheta - (dtheta * dt2) * (1.0f / 6.0f);
    int i;

    for (i = 0; i < count; ++i)
    {
        float dx = xs[i] - ds;
        float dy = ys[i];
        xs[i] = dx * c + dy * s;
        ys[i] = -dx * s + dy * c;
    }
}

static void trajectory_advance(LineFollow *follow, int travel_counts)
{
    float ds;
    float dtheta;

    if (follow->odom_valid)
    {
        ds = follow->odom_ds_mm;
        dtheta = follow->odom_dtheta_rad;
        follow->odom_valid = 0;
    }
    else
    {
        /* Fallback when caller only provides average travel_counts. */
        ds = (float)travel_counts * MM_PER_COUNT;
        if (follow->speed_q8 > 0 && travel_counts > 0)
        {
            dtheta = (2.0f * (float)follow->steer_q8 / (float)follow->speed_q8) *
                     ds / TRACK_WIDTH_MM;
        }
        else
        {
            dtheta = 0.0f;
        }
    }

    if (ds != 0.0f || dtheta != 0.0f)
    {
        if (follow->traj_count > 0)
        {
            transform_points(follow->traj_x, follow->traj_y, follow->traj_count, ds, dtheta);
        }
        if (follow->pred_active && follow->pred_count > 0)
        {
            transform_points(follow->pred_x, follow->pred_y, follow->pred_count, ds, dtheta);
        }
        follow->traj_dist_since_push += (ds >= 0.0f ? ds : -ds);
    }
}

static void trajectory_push(LineFollow *follow, int position_pct)
{
    float obs_y = ((float)position_pct / 200.0f) * SENSOR_HALF_SPAN_MM;

    if (follow->traj_count > 0 && follow->traj_dist_since_push < TRAJ_STEP_MM)
    {
        /* Refresh newest sample in place if the car hasn't moved TRAJ_STEP_MM yet. */
        int last_idx = (follow->traj_head + LINE_TRAJ_CAPACITY - 1) % LINE_TRAJ_CAPACITY;
        follow->traj_x[last_idx] = SENSOR_AHEAD_MM;
        follow->traj_y[last_idx] = obs_y;
        return;
    }

    follow->traj_x[follow->traj_head] = SENSOR_AHEAD_MM;
    follow->traj_y[follow->traj_head] = obs_y;
    follow->traj_head = (uint8_t)((follow->traj_head + 1) % LINE_TRAJ_CAPACITY);
    if (follow->traj_count < LINE_TRAJ_CAPACITY) ++follow->traj_count;
    follow->traj_dist_since_push = 0.0f;
}

/* Fit time/distance-weighted regularized quadratic y(u) = a + b*u + c*u^2
   (u = (x - 115) / 100) in pure float and extrapolate arc ~165mm ahead. */
static void trajectory_build_prediction(LineFollow *follow)
{
    float s0 = 0.0f;
    float s1 = 0.0f;
    float s2 = 0.0f;
    float s3 = 0.0f;
    float s4 = 0.0f;
    float t0 = 0.0f;
    float t1 = 0.0f;
    float t2 = 0.0f;
    float det;
    float inv_det;
    float a;
    float b;
    float c;
    float min_x = 1e6f;
    float max_x = -1e6f;
    float y0;
    float slope;
    float d2;
    float denom;
    float inv_len;
    float curv;
    float px;
    float py;
    float tx;
    float ty;
    float dphi;
    float dphi2;
    float rot_c;
    float rot_s;
    float half_phi;
    float half_phi2;
    float half_c;
    float half_s;
    int start;
    int count;
    int i;

    follow->pred_active = 0;
    follow->pred_count = 0;
    follow->pred_curv = 0.0f;
    if (follow->traj_count < PRED_MIN_POINTS) return;

    count = (int)follow->traj_count;
    start = (count < LINE_TRAJ_CAPACITY) ? 0 : (int)follow->traj_head;

    for (i = 0; i < count; ++i)
    {
        int idx = (start + i) % LINE_TRAJ_CAPACITY;
        float x = follow->traj_x[idx];
        float y = follow->traj_y[idx];
        float u = (x - SENSOR_AHEAD_MM) * 0.01f;
        float u2 = u * u;
        float r = (float)(i + 1) / (float)count;
        float dx_back = (SENSOR_AHEAD_MM > x) ? (SENSOR_AHEAD_MM - x) : 0.0f;
        float w = (0.25f + 0.75f * r * r) / (1.0f + dx_back * 0.015f);

        if (x < min_x) min_x = x;
        if (x > max_x) max_x = x;
        s0 += w;
        s1 += w * u;
        s2 += w * u2;
        s3 += w * u2 * u;
        s4 += w * u2 * u2;
        t0 += w * y;
        t1 += w * y * u;
        t2 += w * y * u2;
    }

    if ((max_x - min_x) < PRED_MIN_SPAN_MM) return;

    /* Light ridge regularization on curvature term prevents blow-up on short arcs. */
    s4 += 0.025f;

    det = s0 * (s2 * s4 - s3 * s3) -
          s1 * (s1 * s4 - s2 * s3) +
          s2 * (s1 * s3 - s2 * s2);
    if (absf(det) < 1e-5f) return;

    inv_det = 1.0f / det;
    a = (t0 * (s2 * s4 - s3 * s3) -
         s1 * (t1 * s4 - t2 * s3) +
         s2 * (t1 * s3 - t2 * s2)) * inv_det;
    b = (s0 * (t1 * s4 - t2 * s3) -
         t0 * (s1 * s4 - s2 * s3) +
         s2 * (s1 * t2 - s2 * t1)) * inv_det;
    c = (s0 * (s2 * t2 - s3 * t1) -
         s1 * (s1 * t2 - s2 * t1) +
         t0 * (s1 * s3 - s2 * s2)) * inv_det;

    y0 = clampf(a, -40.0f, 40.0f);
    slope = clampf(b * 0.01f, -1.2f, 1.2f);
    d2 = 2.0f * c * 0.0001f;
    denom = 1.0f + slope * slope;
    inv_len = inv_sqrtf(denom);
    curv = clampf(d2 * inv_len * inv_len * inv_len,
                  -PRED_MAX_CURV, PRED_MAX_CURV);

    /* Do not hold a dead-straight prediction if the car was centered on a flat
       straight (that would ride parallel down an inter-probe gap); let the fast
       25ms center sweep reacquire straight inter-probe gaps quickly. */
    if (absf(y0) < 3.0f &&
        absf(slope) < 0.08f &&
        absf(curv) < 0.0015f)
    {
        return;
    }

    px = SENSOR_AHEAD_MM;
    py = y0;
    tx = inv_len;
    ty = slope * inv_len;
    dphi = curv * PRED_STEP_MM;
    dphi2 = dphi * dphi;
    rot_c = 1.0f - 0.5f * dphi2;
    rot_s = dphi * (1.0f - dphi2 * (1.0f / 6.0f));
    half_phi = 0.5f * dphi;
    half_phi2 = half_phi * half_phi;
    half_c = 1.0f - 0.5f * half_phi2;
    half_s = half_phi * (1.0f - half_phi2 * (1.0f / 6.0f));

    follow->pred_curv = curv;
    follow->pred_x[0] = px;
    follow->pred_y[0] = py;
    for (i = 1; i < LINE_PRED_POINTS; ++i)
    {
        float tx_mid = tx * half_c - ty * half_s;
        float ty_mid = tx * half_s + ty * half_c;
        float nx;
        float ny;

        px += PRED_STEP_MM * tx_mid;
        py += PRED_STEP_MM * ty_mid;
        nx = tx * rot_c - ty * rot_s;
        ny = tx * rot_s + ty * rot_c;
        tx = nx;
        ty = ny;
        follow->pred_x[i] = px;
        follow->pred_y[i] = py;
    }
    follow->pred_count = LINE_PRED_POINTS;
    follow->pred_active = 1;
}

/* Query predicted virtual sensor position [-200..+200] at x = SENSOR_AHEAD_MM. */
static int trajectory_query_position(LineFollow *follow, int *pred_pos_out)
{
    int i;
    int best_idx = -1;
    float best_dx = 1e6f;
    float y_bar = 0.0f;
    int found = 0;

    if (!follow->pred_active || follow->pred_count == 0) return 0;

    for (i = 0; i + 1 < follow->pred_count; ++i)
    {
        float x0 = follow->pred_x[i];
        float x1 = follow->pred_x[i + 1];
        if ((x0 <= SENSOR_AHEAD_MM && x1 >= SENSOR_AHEAD_MM) ||
            (x0 >= SENSOR_AHEAD_MM && x1 <= SENSOR_AHEAD_MM))
        {
            float dx = x1 - x0;
            float frac = (absf(dx) > 1e-3f) ? ((SENSOR_AHEAD_MM - x0) / dx) : 0.0f;
            y_bar = follow->pred_y[i] + frac * (follow->pred_y[i + 1] - follow->pred_y[i]);
            found = 1;
            break;
        }
    }

    if (!found)
    {
        for (i = 0; i < follow->pred_count; ++i)
        {
            float dx = absf(follow->pred_x[i] - SENSOR_AHEAD_MM);
            if (follow->pred_x[i] >= 90.0f && dx < best_dx)
            {
                best_dx = dx;
                best_idx = i;
            }
        }
        if (best_idx < 0 || best_dx > 25.0f)
        {
            follow->pred_active = 0;
            follow->pred_curv = 0.0f;
            return 0;
        }
        y_bar = follow->pred_y[best_idx];
    }

    if (absf(y_bar) > 55.0f)
    {
        follow->pred_active = 0;
        follow->pred_curv = 0.0f;
        return 0;
    }

    *pred_pos_out = clamp((int)(y_bar * 200.0f / SENSOR_HALF_SPAN_MM), -200, 200);
    return 1;
}

static LineReading read_line(uint64_t votes, int last_position, int search_dir)
{
    LineReading reading;
    int hits[LINE_SENSOR_COUNT];
    int strong_count = 0;
    int soft_count = 0;
    int threshold;
    int probe;
    int in_group = 0;
    int group_weight = 0;
    int group_moment = 0;
    int group_max_hits = 0;
    int has_best = 0;
    int best_pos = 0;
    int best_dist = 0;
    int best_hits = 0;

    memset(&reading, 0, sizeof(reading));

    for (probe = 0; probe < LINE_SENSOR_COUNT; ++probe)
    {
        hits[probe] = (int)(votes & LINE_VOTE_MASK);
        votes >>= LINE_VOTE_BITS;
        if (hits[probe] >= LINE_WINDOW_SAMPLES / 2)
            reading.bar_mask |= (uint8_t)(1u << probe);
        if (hits[probe] >= MIN_BLACK_VOTES) ++strong_count;
        if (hits[probe] >= SOFT_BLACK_VOTES) ++soft_count;
    }

    if (strong_count > 0)
    {
        threshold = MIN_BLACK_VOTES;
        reading.strong_visible = 1;
    }
    else if (soft_count > 0)
    {
        threshold = SOFT_BLACK_VOTES;
        reading.soft_visible = 1;
    }
    else
    {
        return reading;
    }

    /* Evaluate each contiguous black group separately and pick the branch
       closest to last_position (breaking ties consistently by search_dir). */
    for (probe = 0; probe <= LINE_SENSOR_COUNT; ++probe)
    {
        int black = (probe < LINE_SENSOR_COUNT) && (hits[probe] >= threshold);

        if (black)
        {
            if (!in_group)
            {
                ++reading.groups;
                in_group = 1;
                group_weight = 0;
                group_moment = 0;
                group_max_hits = 0;
            }
            ++reading.count;
            group_weight += hits[probe];
            group_moment += (2 * probe - (LINE_SENSOR_COUNT - 1)) * hits[probe];
            if (hits[probe] > group_max_hits) group_max_hits = hits[probe];
        }
        else if (in_group)
        {
            int group_pos = group_moment * 200 / ((LINE_SENSOR_COUNT - 1) * group_weight);
            int dist = magnitude(group_pos - last_position);
            int prefer = 0;

            if (!has_best || dist < best_dist)
            {
                prefer = 1;
            }
            else if (dist == best_dist)
            {
                if (search_dir < 0)
                {
                    prefer = group_pos < best_pos;
                }
                else
                {
                    prefer = group_pos > best_pos;
                }
            }
            if (prefer)
            {
                has_best = 1;
                best_pos = group_pos;
                best_dist = dist;
                best_hits = group_max_hits;
            }
            in_group = 0;
        }
    }

    reading.position = best_pos;
    reading.soft_count = soft_count;
    reading.best_hits = best_hits;
    reading.is_split = (uint8_t)(reading.groups > 1);
    return reading;
}

static void track_line(LineFollow *follow, const LineReading *reading, int base_q8,
                       int gain, int *speed, int *steer)
{
    int difference;
    int change = 0;
    int d_term;
    int abs_pos;
    int abs_raw;
    int speed_pos;
    int speed_pct;
    int shaped_pos;
    int eff_pos;
    int steer_ratio_pct;

    follow->state = LINE_TRACKING;
    follow->lost_ticks = 0;
    follow->lost_distance = 0;
    follow->pred_active = 0;
    follow->pred_curv = 0.0f;
    follow->pred_dir_ticks = 0;
    follow->sweep_ticks = 0;
    follow->pivot_active = 0;

    /* Hardware stuck-edge failsafe: if the exact same lone outermost probe stays
       frozen with zero other probe activity for > 1.6s (> 220 deg circle), stop safely. */
    if (reading->count == 1 &&
        reading->soft_count == 1 &&
        !reading->is_split &&
        magnitude(reading->position) >= EDGE_GUARD_TRIGGER &&
        reading->position == follow->last_position)
    {
        if (follow->stuck_edge_ticks < 65535u) ++follow->stuck_edge_ticks;
        if (follow->stuck_edge_ticks >= STUCK_EDGE_TICKS)
        {
            follow->state = LINE_LOST;
            return;
        }
    }
    else
    {
        follow->stuck_edge_ticks = 0;
    }

    if (reading->count >= WIDE_MIN_PROBES && reading->groups == 1)
    {
        /* Conservative junction / T-bar handling: slow down and keep straight. */
        if (magnitude(follow->last_position) <= MID_POSITION)
        {
            follow->fork_guard_ticks = FORK_GUARD_TICKS;
        }
        follow->position_valid = 0;
        follow->edge_confirm = 0;
        follow->straight_ticks = 0;
        follow->pos_trend = 0;
        *speed = base_q8 * WIDE_SPEED_PERCENT / 100;
        *steer = 0;
        return;
    }

    if (reading->count == 3 &&
        reading->groups == 1 &&
        ((follow->position_valid && magnitude(follow->position) <= MID_POSITION) ||
         (follow->fork_guard_ticks > 0 && magnitude(follow->last_position) <= MID_POSITION)))
    {
        /* 3-probe fork-merge suppression near center: avoid lateral pull into
           the diverging branch and re-anchor last_position toward center. */
        follow->fork_guard_ticks = FORK_GUARD_TICKS;
        follow->position /= 2;
        follow->last_position /= 2;
        follow->edge_confirm = 0;
        follow->straight_ticks = 0;
        *speed = base_q8 * WIDE_SPEED_PERCENT / 100;
        *steer = 0;
        return;
    }

    if (reading->is_split)
    {
        follow->fork_guard_ticks = FORK_GUARD_TICKS;
    }
    else if (follow->fork_guard_ticks > 0)
    {
        if ((follow->position_valid || magnitude(follow->last_position) <= MID_POSITION) &&
            reading->count <= 2 &&
            magnitude(reading->position - follow->last_position) >= FORK_JUMP_THRESHOLD)
        {
            /* Suppress single-tick branch-bridging jump (e.g. X4 -> X5+X6)
               within a fork zone so last_position stays anchored on main. */
            --follow->fork_guard_ticks;
            follow->edge_confirm = 0;
            follow->straight_ticks = 0;
            *speed = base_q8 * WIDE_SPEED_PERCENT / 100;
            *steer = 0;
            return;
        }
        --follow->fork_guard_ticks;
    }

    /* Guard only brief (< 2.5ms) lone outer-edge spikes while steadily centered;
       a solid (>= 25/50) outer hit is a real sharp turn and responds immediately. */
    if (follow->position_valid &&
        magnitude(follow->position) <= EDGE_GUARD_POS &&
        follow->straight_ticks >= EDGE_GUARD_MIN_STRAIGHT &&
        reading->count == 1 &&
        magnitude(reading->position) >= EDGE_GUARD_TRIGGER &&
        reading->best_hits < EDGE_GUARD_MAX_HITS &&
        !follow->edge_confirm)
    {
        int edge_dir = reading->position < 0 ? -1 : 1;
        int guarded_pos = edge_dir * EDGE_GUARD_CAP;

        difference = guarded_pos - follow->position;
        change = difference / POSITION_FILTER_DIV;
        if (!change) change = difference;
        follow->position += change;
        follow->last_position = guarded_pos;
        follow->search_dir = (int8_t)edge_dir;
        follow->pos_trend = (int8_t)edge_dir;
        follow->edge_confirm = 1;
        follow->straight_ticks = 0;

        *speed = base_q8 * (100 - SLOWDOWN_PER_PROBE) / 100;
        *steer = (*speed) * (gain * guarded_pos / 100) / 100;
        return;
    }

    follow->edge_confirm = 0;

    if (follow->position_valid)
    {
        difference = reading->position - follow->position;
        if (magnitude(reading->position) <= STRAIGHT_POS_LIMIT)
        {
            follow->pos_trend = 0;
        }
        else if (difference > TREND_DEADBAND)
        {
            follow->pos_trend = 1;
        }
        else if (difference < -TREND_DEADBAND)
        {
            follow->pos_trend = -1;
        }

        change = difference / POSITION_FILTER_DIV;
        if (!change) change = difference;
        follow->position += change;
    }
    else
    {
        follow->position = reading->position;
        follow->position_valid = 1;
        if (reading->position > TREND_DEADBAND) follow->pos_trend = 1;
        else if (reading->position < -TREND_DEADBAND) follow->pos_trend = -1;
        else follow->pos_trend = 0;
    }

    follow->last_position = reading->position;
    if (reading->position != 0)
    {
        follow->search_dir = (int8_t)(reading->position < 0 ? -1 : 1);
    }
    else if (magnitude(follow->steer_q8) > STEER_IN_STEP)
    {
        follow->search_dir = (int8_t)(follow->steer_q8 < 0 ? -1 : 1);
    }

    if (magnitude(reading->position) <= STRAIGHT_POS_LIMIT &&
        !reading->is_split &&
        reading->count <= STRAIGHT_MAX_PROBES)
    {
        if (follow->straight_ticks < 255) ++follow->straight_ticks;
    }
    else
    {
        follow->straight_ticks = 0;
    }

    /* Record clean, filtered single-line observation into body-frame history. */
    if (!reading->is_split && reading->count <= 2 && !follow->edge_confirm)
    {
        trajectory_push(follow, follow->position);
    }

    /* Asymmetric filtered PD: calm outward steps, bounded return damping so
       S-bend left-to-right transitions never kick into violent opposite steer. */
    if ((change > 0 && follow->position < 0) ||
        (change < 0 && follow->position > 0) ||
        (follow->position == 0 && change != 0))
    {
        d_term = change * D_RETURN_NUM / D_RETURN_DEN;
    }
    else
    {
        d_term = change * D_OUTWARD_NUM / D_OUTWARD_DEN;
    }
    d_term = clamp(d_term, -80, 80);

    abs_pos = magnitude(follow->position);
    abs_raw = magnitude(reading->position);
    speed_pos = abs_raw > abs_pos ? abs_raw : abs_pos;

    shaped_pos = shape_position(follow->position);
    eff_pos = shaped_pos + d_term;

    if (speed_pos <= STRAIGHT_POS_LIMIT && follow->straight_ticks >= STRAIGHT_HOLD_TICKS)
    {
        *speed = base_q8;
    }
    else
    {
        speed_pct = 100 - SLOWDOWN_PER_PROBE * speed_pos / 100;
        if (speed_pct < MIN_TRACK_SPEED_PCT) speed_pct = MIN_TRACK_SPEED_PCT;
        *speed = base_q8 * speed_pct / 100;
    }
    if (reading->is_split || reading->count >= SPLIT_MIN_PROBES)
    {
        int split_speed = base_q8 * SPLIT_SPEED_PERCENT / 100;
        if (*speed > split_speed) *speed = split_speed;
    }

    steer_ratio_pct = gain * eff_pos / 100;
    *steer = (*speed) * steer_ratio_pct / 100;
}

static void search_for_line(LineFollow *follow, int base_q8, int gain, int travel,
                            int *speed, int *steer)
{
    int abs_last = magnitude(follow->last_position);
    int near_center = abs_last < EDGE_POSITION;
    int returning_inward;
    int direction;
    int eff_base = clamp(base_q8 / LINE_SPEED_UNIT, 4, 16);
    int base_tick_limit = near_center ? CENTER_LOST_TICKS : EDGE_LOST_TICKS;
    int tick_limit = base_tick_limit * 8 / eff_base;
    int distance_limit = near_center ? CENTER_DISTANCE_LIMIT : EDGE_DISTANCE_LIMIT;
    int pred_limit = PRED_MAX_TICKS;
    int pred_pos = 0;
    int leg0_ticks;
    int rem;
    int leg;
    int rem_in_leg;
    int leg_dur = SWEEP_BASE_TICKS;
    int sweep_dir;
    int target_pct;
    int ramp_ticks;
    int min_leg_pct;
    int pct;
    int spd_pct;

    if (follow->last_position != 0)
    {
        direction = follow->last_position < 0 ? -1 : 1;
    }
    else if (follow->pos_trend != 0)
    {
        direction = follow->pos_trend;
    }
    else if (follow->search_dir != 0)
    {
        direction = follow->search_dir;
    }
    else
    {
        direction = 1;
    }

    returning_inward = (follow->last_position != 0) &&
                       ((follow->pos_trend * follow->last_position) < 0);

    ++follow->lost_ticks;
    follow->lost_distance += magnitude(travel);
    if (follow->lost_ticks == 1)
    {
        follow->pred_dir_ticks = 0;
        follow->sweep_ticks = 0;
        follow->pivot_active = 0;
        if (follow->stuck_edge_ticks < PRED_STUCK_EDGE_MAX_TICKS)
        {
            trajectory_build_prediction(follow);
        }
        else
        {
            follow->pred_active = 0;
            follow->pred_curv = 0.0f;
        }
    }
    follow->stuck_edge_ticks = 0;
    follow->edge_confirm = 0;
    follow->straight_ticks = 0;
    if (follow->lost_ticks > POS_HOLD_TICKS)
    {
        follow->position_valid = 0;
    }

    if (follow->lost_ticks >= tick_limit || follow->lost_distance >= distance_limit)
    {
        follow->state = LINE_LOST;
        follow->pred_active = 0;
        follow->pred_curv = 0.0f;
        follow->pivot_active = 0;
        return;
    }

    /* Phase 1: After the brief GAP_TICKS (25ms) grace window so normal 1-4 tick
       inter-probe flickers are untouched, use odometry + weighted quadratic-arc
       trajectory prediction with guarded curvature feedforward across up to ~660ms. */
    if (follow->pred_active && follow->lost_ticks > GAP_TICKS)
    {
        if (follow->lost_ticks <= pred_limit &&
            trajectory_query_position(follow, &pred_pos))
        {
            int pred_abs = magnitude(pred_pos);
            int pred_spd_pct = (pred_abs >= EDGE_POSITION) ?
                               PRED_EDGE_SPEED_PERCENT : PRED_SPEED_PERCENT;
            int cap_spd = base_q8 * pred_spd_pct / 100;
            int shaped_pred = shape_position(pred_pos);
            int ratio_pct = gain * shaped_pred / 100;
            float ff_f = 0.5f * TRACK_WIDTH_MM * follow->pred_curv * 100.0f * PRED_FF_GAIN;
            int ff_ratio_pct;
            int active_dir = 0;
            float abs_curv = absf(follow->pred_curv);
            int curv_dir = (follow->pred_curv < 0.0f) ? -1 : 1;
            int pred_dir = (pred_pos != 0) ? (pred_pos < 0 ? -1 : 1) : curv_dir;

            if (follow->lost_ticks > PRED_FF_DECAY_START_TICKS &&
                pred_limit > PRED_FF_DECAY_START_TICKS)
            {
                float span = (float)(pred_limit - PRED_FF_DECAY_START_TICKS);
                float over = (float)(follow->lost_ticks - PRED_FF_DECAY_START_TICKS);
                ff_f *= 1.0f - 0.5f * (over / span);
            }
            ff_ratio_pct = clamp((int)ff_f, -PRED_FF_MAX_PCT, PRED_FF_MAX_PCT);

            /* Curvature deadband, feedback-opposition guard, and zero-crossing guard. */
            if (abs_curv < 0.0015f)
            {
                ff_ratio_pct = 0;
            }
            if (pred_pos != 0 &&
                ((ff_ratio_pct > 0 && pred_pos < 0) ||
                 (ff_ratio_pct < 0 && pred_pos > 0)))
            {
                ff_ratio_pct = 0;
            }
            if (magnitude(follow->last_steer_q8) > STEER_IN_STEP)
            {
                active_dir = (follow->last_steer_q8 > 0) ? 1 : -1;
            }
            else if (follow->search_dir != 0)
            {
                active_dir = (follow->search_dir > 0) ? 1 : -1;
            }
            if (active_dir != 0 && pred_abs < 40)
            {
                if (ff_ratio_pct * active_dir < 0 ||
                    (ratio_pct + ff_ratio_pct) * active_dir < 0)
                {
                    ff_ratio_pct = 0;
                }
            }
            ratio_pct += ff_ratio_pct;

            if (!near_center &&
                (pred_abs >= PRED_PIVOT_TRIGGER ||
                 (abs_curv >= PRED_PIVOT_CURV && pred_dir * follow->last_position > 0)))
            {
                int pivot_pct = pred_dir * EDGE_PIVOT_STEER_PCT;
                if (magnitude(pivot_pct) > magnitude(ratio_pct))
                {
                    ratio_pct = pivot_pct;
                }
                cap_spd = base_q8 * SEARCH_SPEED_PERCENT / 100;
                follow->pivot_active = 1;
            }
            else
            {
                follow->pivot_active = 0;
            }

            follow->state = LINE_SEARCHING;
            *speed = (follow->speed_q8 && follow->speed_q8 < cap_spd) ?
                     follow->speed_q8 : cap_spd;
            *steer = (*speed) * ratio_pct / 100;
            if ((*steer) * direction > 0 && follow->pred_dir_ticks < 65535u)
            {
                ++follow->pred_dir_ticks;
            }
            if (pred_pos != 0)
            {
                follow->search_dir = (int8_t)(pred_pos < 0 ? -1 : 1);
            }
            return;
        }
        follow->pred_active = 0;
        follow->pred_curv = 0.0f;
        follow->pivot_active = 0;
    }
    else if (follow->lost_ticks > pred_limit)
    {
        follow->pred_active = 0;
        follow->pred_curv = 0.0f;
        follow->pivot_active = 0;
    }

    /* Brief gap/coast grace period before Phase 2 sweep (only prior to sweep start). */
    if (follow->sweep_ticks == 0)
    {
        if (returning_inward && follow->lost_ticks <= RETURN_COAST_TICKS)
        {
            int cap_spd = base_q8 * GAP_SPEED_PERCENT / 100;

            follow->state = LINE_GAP;
            follow->pivot_active = 0;
            *speed = (follow->speed_q8 && follow->speed_q8 < cap_spd) ?
                     follow->speed_q8 : cap_spd;
            *steer = (follow->lost_ticks == 1) ? (follow->steer_q8 * 4 / 10) : 0;
            return;
        }

        if (!returning_inward && abs_last < MID_POSITION && follow->lost_ticks <= GAP_TICKS)
        {
            follow->state = LINE_GAP;
            follow->pivot_active = 0;
            *speed = base_q8 * GAP_SPEED_PERCENT / 100;
            *steer = (follow->pos_trend != 0) ?
                     follow->pos_trend * (*speed * 18 / 100) : 0;
            return;
        }

        if (!returning_inward &&
            abs_last >= MID_POSITION &&
            abs_last < EDGE_POSITION &&
            follow->lost_ticks <= MID_BOOST_TICKS)
        {
            follow->state = LINE_GAP;
            follow->pivot_active = 0;
            *speed = base_q8 * MID_SEARCH_SPEED_PERCENT / 100;
            *steer = direction * (*speed * 18 / 100);
            return;
        }
    }

    /* Phase 2: Unified smooth progressive widening sweep. */
    follow->state = LINE_SEARCHING;
    if (follow->sweep_ticks < 65535u) ++follow->sweep_ticks;

    /* Leg 0: initial commit toward inferred direction. */
    if (abs_last >= EDGE_POSITION && !returning_inward)
    {
        leg0_ticks = (follow->pred_dir_ticks >= EDGE_FIRST_LEG_TICKS) ?
                     0 : (EDGE_FIRST_LEG_TICKS - (int)follow->pred_dir_ticks);
        if ((int)follow->sweep_ticks <= leg0_ticks)
        {
            follow->pivot_active = 1;
            *speed = base_q8 * SEARCH_SPEED_PERCENT / 100;
            *steer = direction * (*speed * EDGE_PIVOT_STEER_PCT / 100);
            return;
        }
    }
    else if (follow->last_position == 0 &&
             follow->search_dir == 0 &&
             follow->pos_trend == 0)
    {
        leg0_ticks = BLIND_FIRST_SWEEP_TICKS;
        if ((int)follow->sweep_ticks <= leg0_ticks)
        {
            pct = 18 + 20 * (int)follow->sweep_ticks / leg0_ticks;
            follow->pivot_active = 0;
            *speed = base_q8 * BLIND_SEARCH_SPEED_PERCENT / 100;
            *steer = direction * (*speed * pct / 100);
            return;
        }
    }
    else
    {
        int start_pct = (abs_last >= MID_POSITION && !returning_inward) ? 24 : 20;
        int end_pct = (abs_last >= MID_POSITION && !returning_inward) ?
                      44 : (returning_inward ? 30 : 38);

        leg0_ticks = (abs_last >= MID_POSITION && !returning_inward) ?
                     MID_FIRST_SWEEP_TICKS : CENTER_FIRST_SWEEP_TICKS;
        if ((int)follow->sweep_ticks <= leg0_ticks)
        {
            pct = start_pct + (end_pct - start_pct) * (int)follow->sweep_ticks / leg0_ticks;
            spd_pct = (abs_last >= MID_POSITION) ?
                      MID_SEARCH_SPEED_PERCENT : CENTER_SEARCH_SPEED_PERCENT;
            follow->pivot_active = 0;
            *speed = base_q8 * spd_pct / 100;
            *steer = direction * (*speed * pct / 100);
            return;
        }
    }

    /* Alternating progressive widening legs (leg = 0, 1, 2, ...). */
    rem = (int)follow->sweep_ticks - leg0_ticks;
    leg = 0;
    rem_in_leg = rem;
    for (;;)
    {
        int dur = SWEEP_BASE_TICKS + leg * SWEEP_INC_TICKS;
        if (dur > SWEEP_MAX_TICKS) dur = SWEEP_MAX_TICKS;
        if (rem_in_leg <= dur)
        {
            leg_dur = dur;
            break;
        }
        rem_in_leg -= dur;
        ++leg;
    }

    sweep_dir = (leg % 2 == 0) ? -direction : direction;
    if (abs_last >= EDGE_POSITION && !returning_inward)
    {
        target_pct = 55 + leg * 11;
    }
    else if (abs_last >= MID_POSITION && !returning_inward)
    {
        target_pct = 46 + leg * 11;
    }
    else
    {
        target_pct = 42 + leg * 11;
    }
    if (target_pct > 85) target_pct = 85;

    ramp_ticks = SWEEP_RAMP_TICKS;
    if (ramp_ticks > leg_dur / 3) ramp_ticks = leg_dur / 3;
    if (ramp_ticks < 1) ramp_ticks = 1;
    min_leg_pct = target_pct / 2;
    if (rem_in_leg < ramp_ticks)
    {
        pct = min_leg_pct + (target_pct - min_leg_pct) * rem_in_leg / ramp_ticks;
    }
    else
    {
        pct = target_pct;
    }

    spd_pct = clamp(53 - (pct - 40) * 8 / 45, 45, 55);
    follow->pivot_active = 0;
    *speed = base_q8 * spd_pct / 100;
    *steer = sweep_dir * (*speed * pct / 100);
}

/* Locate the same trailing edge at both ends of the 70mm probe row. Bring
   the first contact into the current body frame as the car moves and turns. */
static int measure_crossbar(LineFollow *follow, uint8_t mask)
{
    Crossbar *bar = &follow->bar;
    unsigned int pairs = mask & (mask >> 1);
    float dx, dy;
    int side;

    if (pairs & (pairs >> 2)) bar->wide_ticks = BAR_EDGE_MEMORY_TICKS;
    else if (bar->wide_ticks) --bar->wide_ticks;

    for (side = 0; side < 2; ++side)
    {
        unsigned int bit = side == 0 ? 0x01u : 0x80u;
        if (mask & bit)
        {
            bar->edge_ticks[side] = 0;
        }
        else if (bar->previous_mask & bit)
        {
            bar->edge_x[side] = SENSOR_AHEAD_MM;
            bar->edge_y[side] = side == 0 ? -SENSOR_HALF_SPAN_MM : SENSOR_HALF_SPAN_MM;
            bar->edge_ticks[side] = BAR_EDGE_MEMORY_TICKS;
        }
        else if (bar->edge_ticks[side])
        {
            --bar->edge_ticks[side];
            transform_points(&bar->edge_x[side], &bar->edge_y[side], 1,
                             follow->odom_ds_mm, follow->odom_dtheta_rad);
        }
    }
    bar->previous_mask = mask;
    if (!bar->wide_ticks || !bar->edge_ticks[0] || !bar->edge_ticks[1]) return 0;

    dx = bar->edge_x[1] - bar->edge_x[0];
    dy = bar->edge_y[1] - bar->edge_y[0];
    if (dy < SENSOR_HALF_SPAN_MM || absf(dx) > 1.5f * dy) return 0;
    /* +x is forward, +y is right. The forward normal to (dx,dy) is (dy,-dx). */
    bar->yaw_error_rad = atan2f(-dx, dy);
    return 1;
}

static LineTargets drive_crossbar(LineFollow *follow, int base_q8)
{
    Crossbar *bar = &follow->bar;
    LineTargets target = {0, 0};
    float remaining_mm;
    int cruise, trim;

    if (!follow->odom_valid)
    {
        follow->state = LINE_LOST;
        return target;
    }
    follow->odom_valid = 0;
    bar->yaw_error_rad -= follow->odom_dtheta_rad;
    ++bar->motion_ticks;
    if (follow->state == LINE_BAR_ALIGN)
    {
        if (bar->motion_ticks >= BAR_ALIGN_LIMIT_TICKS)
        {
            follow->state = LINE_LOST;
            return target;
        }
        if (absf(bar->yaw_error_rad) <= BAR_YAW_TOLERANCE_RAD)
        {
            if (absf(follow->odom_dtheta_rad) > 0.005f || absf(follow->odom_ds_mm) > 0.5f)
                bar->settled_ticks = 0;
            else if (++bar->settled_ticks >= BAR_SETTLE_TICKS)
            {
                follow->state = LINE_BAR_STRAIGHT;
                bar->distance_mm = 0.0f;
                bar->motion_ticks = 0;
            }
            return target;
        }
        bar->settled_ticks = 0;
        trim = clamp((int)(absf(bar->yaw_error_rad) * 16.0f * LINE_SPEED_UNIT),
                     LINE_SPEED_UNIT, 3 * LINE_SPEED_UNIT);
        target.left_q8 = bar->yaw_error_rad > 0.0f ? trim : -trim;
        target.right_q8 = -target.left_q8;
        return target;
    }

    bar->distance_mm += follow->odom_ds_mm;
    remaining_mm = BAR_DRIVE_MM - bar->distance_mm;
    if (remaining_mm <= 0.0f)
    {
        follow->state = LINE_FINISHED;
        return target;
    }
    /* Allow three nominal travel times plus two seconds for acceleration. */
    if (bar->motion_ticks > 2000 / LINE_PERIOD_MS +
        (int)(3.0f * BAR_DRIVE_MM / MM_PER_COUNT) / (base_q8 / LINE_SPEED_UNIT))
    {
        follow->state = LINE_LOST;
        return target;
    }
    cruise = clamp((int)(remaining_mm * 0.20f * LINE_SPEED_UNIT), LINE_SPEED_UNIT, base_q8);
    trim = clamp((int)(bar->yaw_error_rad * 16.0f * LINE_SPEED_UNIT), -cruise / 2, cruise / 2);
    target.left_q8 = cruise + trim;
    target.right_q8 = cruise - trim;
    return target;
}

LineTargets LineFollow_Update(LineFollow *follow, uint64_t votes,
                              int base_counts, int gain, int travel_counts)
{
    LineTargets targets = {0, 0};
    LineReading reading;
    int speed = 0;
    int steer = 0;
    int limit;
    int max_ratio_pct;
    int min_speed;
    int max_speed;
    int outer_limit;
    int base_q8;
    int steer_min;
    int steer_max;

    if (base_counts <= 0 || follow->state == LINE_LOST || follow->state == LINE_FINISHED)
        return targets;
    base_q8 = clamp(base_counts, 0, LINE_MAX_BASE_COUNTS) * LINE_SPEED_UNIT;
    if (follow->state == LINE_BAR_ALIGN || follow->state == LINE_BAR_STRAIGHT)
        return drive_crossbar(follow, base_q8);
    gain = clamp(gain, 0, LINE_MAX_GAIN);

    reading = read_line(votes, follow->last_position, follow->search_dir);
    if (follow->odom_valid && votes != LINE_VOTES_INCOMPLETE &&
        measure_crossbar(follow, reading.bar_mask))
    {
        follow->state = LINE_BAR_ALIGN;
        follow->lost_ticks = 0;
        follow->position = 0;
        follow->odom_valid = 0;
        return targets;
    }

    /* Advance body-frame history & predicted waypoints using encoder odometry. */
    trajectory_advance(follow, travel_counts);

    if (reading.strong_visible)
    {
        /* Any strong (>= 6/50 = 0.6ms) detection immediately reacquires tracking. */
        track_line(follow, &reading, base_q8, gain, &speed, &steer);
    }
    else
    {
        search_for_line(follow, base_q8, gain, travel_counts, &speed, &steer);
        if (reading.soft_visible && follow->state != LINE_LOST)
        {
            if (reading.position != 0)
            {
                int soft_dir = reading.position < 0 ? -1 : 1;
                int soft_abs = magnitude(reading.position);
                int soft_pct = soft_abs >= EDGE_POSITION ? 55 :
                               (soft_abs >= MID_POSITION ? 26 : 16);

                follow->search_dir = (int8_t)soft_dir;
                steer = soft_dir * (speed * soft_pct / 100);
            }
            else
            {
                steer = 0;
            }
        }
    }

    follow->recent_hits = (uint8_t)(((follow->recent_hits << 1) | reading.strong_visible) & 3);

    if (follow->state == LINE_LOST)
    {
        follow->speed_q8 = 0;
        follow->steer_q8 = 0;
        return targets;
    }

    /* Fast corner/gap braking, smooth acceleration back to cruise speed. */
    {
        int edge_pivot = (follow->state == LINE_SEARCHING &&
                          magnitude(follow->last_position) >= EDGE_POSITION &&
                          follow->pivot_active);
        int inner_allowance = edge_pivot ? INNER_REVERSE_CAP : 0;
        int steer_cap_by_speed;

        min_speed = follow->speed_q8 - DECEL_STEP;
        if (magnitude(follow->steer_q8) > STEER_OUT_STEP + inner_allowance &&
            min_speed < magnitude(follow->steer_q8) - STEER_OUT_STEP - inner_allowance)
        {
            min_speed = magnitude(follow->steer_q8) - STEER_OUT_STEP - inner_allowance;
        }
        max_speed = follow->speed_q8 + ACCEL_STEP;
        if (max_speed > OUTER_CAP - magnitude(follow->steer_q8) + STEER_OUT_STEP)
        {
            max_speed = OUTER_CAP - magnitude(follow->steer_q8) + STEER_OUT_STEP;
        }
        if (max_speed > OUTER_CAP) max_speed = OUTER_CAP;
        if (max_speed < min_speed) max_speed = min_speed;
        follow->speed_q8 = clamp(speed, min_speed, max_speed);

        /* Continuous curvature limit: calm near center (34%..50%), high tight-hairpin
           authority toward +/-200 (up to 92%), 85% in progressive search/prediction,
           and 115% pivot in outer-edge catch. */
        if (edge_pivot)
        {
            max_ratio_pct = 115;
        }
        else if (follow->state == LINE_SEARCHING || follow->pred_active)
        {
            max_ratio_pct = 85;
        }
        else
        {
            int pos_abs = magnitude(follow->position);
            if (pos_abs <= 100)
            {
                max_ratio_pct = 34 + pos_abs * 16 / 100;
            }
            else
            {
                max_ratio_pct = 50 + (pos_abs - 100) * 42 / 100;
                if (max_ratio_pct > 92) max_ratio_pct = 92;
            }
        }

        steer_cap_by_speed = follow->speed_q8 + inner_allowance;
        limit = clamp(follow->speed_q8 * max_ratio_pct / 100, 0, MAX_STEER);
        outer_limit = OUTER_CAP - follow->speed_q8;
        if (outer_limit < limit) limit = outer_limit;
        if (steer_cap_by_speed < limit) limit = steer_cap_by_speed;
        if (limit < 0) limit = 0;

        steer = clamp(steer, -limit, limit);

        /* Asymmetric slew rate: fast unwind back to 0, but never jump past 0 into
           the opposite turn by more than STEER_IN_STEP (prevents S-bend snap!). */
        if (follow->steer_q8 > 0)
        {
            steer_min = follow->steer_q8 - STEER_OUT_STEP;
            if (steer_min < -STEER_IN_STEP) steer_min = -STEER_IN_STEP;
            steer_max = follow->steer_q8 + STEER_IN_STEP;
        }
        else if (follow->steer_q8 < 0)
        {
            steer_min = follow->steer_q8 - STEER_IN_STEP;
            steer_max = follow->steer_q8 + STEER_OUT_STEP;
            if (steer_max > STEER_IN_STEP) steer_max = STEER_IN_STEP;
        }
        else
        {
            steer_min = -STEER_IN_STEP;
            steer_max = STEER_IN_STEP;
        }

        steer = clamp(steer, steer_min, steer_max);
        steer = clamp(steer, -steer_cap_by_speed, steer_cap_by_speed);
        outer_limit = OUTER_CAP - follow->speed_q8;
        follow->steer_q8 = clamp(steer, -outer_limit, outer_limit);
        follow->last_steer_q8 = (int16_t)follow->steer_q8;
    }

    targets.left_q8 = follow->speed_q8 + follow->steer_q8;
    targets.right_q8 = follow->speed_q8 - follow->steer_q8;
    return targets;
}
