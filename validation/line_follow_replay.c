#include "../USER/line_follow.h"
#include "../HAREWER/PID/pid.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum
{
    BASE = 8,
    GAIN = 16,
    COMP_BASE = 8,
    COMP_GAIN = 16,
    MAX_STEER_Q8 = LINE_SPEED_UNIT * 4,
    MAX_TARGET_Q8 = 15 * LINE_SPEED_UNIT,
    STEER_IN_STEP_Q8 = LINE_SPEED_UNIT / 6,
    STEER_OUT_STEP_Q8 = LINE_SPEED_UNIT / 2,
    INNER_REVERSE_CAP_Q8 = STEER_OUT_STEP_Q8,
    CENTER_LOST_TICKS_EXP = 2200 / LINE_PERIOD_MS,
    EDGE_LOST_TICKS_EXP = 2400 / LINE_PERIOD_MS,
    EDGE_FIRST_LEG_TICKS_EXP = 260 / LINE_PERIOD_MS,
    STUCK_EDGE_TICKS_EXP = 1600 / LINE_PERIOD_MS,
    TRACK_MAX_SEGMENTS = 16
};

static const double PI_VAL = 3.14159265358979323846;

static uint64_t steady_votes(uint8_t white)
{
    LineSampler sampler = {0};
    uint64_t votes = LINE_VOTES_INCOMPLETE;
    int i;

    for (i = 0; i < LINE_WINDOW_SAMPLES; ++i)
    {
        assert(votes == LINE_VOTES_INCOMPLETE);
        votes = LineSampler_Push(&sampler, white);
    }
    assert(votes != LINE_VOTES_INCOMPLETE);
    return votes;
}

static uint64_t soft_votes_for_mask(uint8_t black_mask, uint8_t vote_count)
{
    uint64_t votes = 0;
    int probe;

    for (probe = 0; probe < LINE_SENSOR_COUNT; ++probe)
    {
        if (black_mask & (1u << probe))
        {
            votes |= (uint64_t)(vote_count & LINE_VOTE_MASK) << (LINE_VOTE_BITS * probe);
        }
    }
    return votes;
}

static int count_black_groups(uint8_t white)
{
    int groups = 0;
    int in_group = 0;
    int p;

    for (p = 0; p < LINE_SENSOR_COUNT; ++p)
    {
        int black = !(white & (1u << p));
        if (black && !in_group)
        {
            ++groups;
            in_group = 1;
        }
        else if (!black)
        {
            in_group = 0;
        }
    }
    return groups;
}

static LineTargets step_cfg(LineFollow *follow, uint64_t votes,
                            int base_counts, int gain, int travel)
{
    int old_steer = follow->steer_q8;
    LineTargets target = LineFollow_Update(follow, votes, base_counts, gain, travel);

    if (follow->state == LINE_SEARCHING && abs(follow->last_position) >= 140)
    {
        assert(target.left_q8 >= -INNER_REVERSE_CAP_Q8 &&
               target.right_q8 >= -INNER_REVERSE_CAP_Q8);
    }
    else
    {
        assert(target.left_q8 >= 0 && target.right_q8 >= 0);
    }
    assert(target.left_q8 <= MAX_TARGET_Q8 && target.right_q8 <= MAX_TARGET_Q8);
    assert(abs(target.left_q8 - target.right_q8) <= 2 * MAX_STEER_Q8);
    if (follow->state != LINE_LOST)
    {
        int delta = follow->steer_q8 - old_steer;
        if (old_steer > 0)
        {
            assert(delta >= -STEER_OUT_STEP_Q8 && delta <= STEER_IN_STEP_Q8);
            assert(follow->steer_q8 >= -STEER_IN_STEP_Q8);
        }
        else if (old_steer < 0)
        {
            assert(delta >= -STEER_IN_STEP_Q8 && delta <= STEER_OUT_STEP_Q8);
            assert(follow->steer_q8 <= STEER_IN_STEP_Q8);
        }
        else
        {
            assert(abs(delta) <= STEER_IN_STEP_Q8);
        }
    }
    return target;
}

static LineTargets step(LineFollow *follow, uint64_t votes, int travel)
{
    return step_cfg(follow, votes, BASE, GAIN, travel);
}

static void replay_votes_and_steering(void)
{
    const uint64_t center = steady_votes(0xE7);     /* X4+X5 (bits 3,4 = 0) */
    const uint64_t inner_left = steady_votes(0xF3); /* X3+X4 (bits 2,3 = 0) -> -57 */
    const uint64_t far_left = steady_votes(0xFE);   /* X1 (bit 0 = 0) -> -200 */
    const uint64_t far_right = steady_votes(0x7F);  /* X8 (bit 7 = 0) -> +200 */
    const uint64_t wide = steady_votes(0x00);       /* all 8 probes black */
    LineSampler sampler = {0};
    LineFollow follow;
    LineTargets target;
    uint64_t votes = 0;
    int i;

    LineFollow_Reset(&follow);
    for (i = 0; i < LINE_WINDOW_SAMPLES; ++i)
    {
        votes = LineSampler_Push(&sampler, i < 4 ? 0x67 : 0xE7);
    }
    assert(votes == (center | ((uint64_t)4u << (LINE_VOTE_BITS * 7))));
    for (i = 0; i < 160; ++i) target = step(&follow, votes, 0);
    assert(target.left_q8 == BASE * LINE_SPEED_UNIT);
    assert(target.right_q8 == target.left_q8);

    for (i = 0; i < 30; ++i) target = step(&follow, inner_left, 0);
    assert(follow.position == -57);
    assert(target.left_q8 < target.right_q8);
    assert((target.right_q8 - target.left_q8) % LINE_SPEED_UNIT != 0);

    for (i = 0; i < 40; ++i) target = step(&follow, far_left, 0);
    assert(follow.position == -200);
    assert(target.left_q8 < target.right_q8);
    assert(follow.speed_q8 >= 3 * LINE_SPEED_UNIT && follow.speed_q8 <= 4 * LINE_SPEED_UNIT);

    for (i = 0; i < 40; ++i) target = step(&follow, far_right, 0);
    assert(follow.position == 200);
    assert(target.left_q8 > target.right_q8);

    for (i = 0; i < 30; ++i) target = step(&follow, wide, 0);
    assert(target.left_q8 == target.right_q8);
    assert(follow.last_position == 200);
    assert(follow.speed_q8 < BASE * LINE_SPEED_UNIT);
}

static void replay_loss_limits(void)
{
    const uint64_t center = steady_votes(0xE7);
    const uint64_t edge = steady_votes(0xFE);
    const uint64_t soft_center = soft_votes_for_mask(0x18, 3);
    const uint64_t soft_edge = soft_votes_for_mask(0x01, 3);
    LineTargets last;
    LineFollow follow;
    int i;
    int saw_left = 0;
    int saw_right = 0;
    int recovery_speed;

    /* 1. Continuous center loss reaches CENTER_LOST_TICKS (2000 ms) and latches. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 160; ++i) step(&follow, center, 0);
    step(&follow, 0, 0);
    assert(follow.state == LINE_GAP && follow.speed_q8 <= BASE * LINE_SPEED_UNIT);
    for (i = 1; i < CENTER_LOST_TICKS_EXP - 1; ++i)
    {
        step(&follow, 0, 0);
        assert(follow.lost_ticks == i + 1);
        assert(follow.state != LINE_LOST);
        if (follow.steer_q8 > 0) saw_right = 1;
        if (follow.steer_q8 < 0) saw_left = 1;
    }
    last = step(&follow, 0, 0);
    assert(follow.state == LINE_LOST && last.left_q8 == 0 && last.right_q8 == 0);
    assert(saw_right && saw_left);
    last = step(&follow, center, 0);
    assert(follow.state == LINE_LOST && last.left_q8 == 0 && last.right_q8 == 0);

    /* 2. Continuous edge loss runs Stage 1 (turn toward edge for 260 ms) then
       Stage 2 (reverse sweep opposite direction for S-bend recovery) until 860 ms. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 60; ++i) step(&follow, edge, 0);
    saw_left = 0;
    saw_right = 0;
    for (i = 0; i < EDGE_LOST_TICKS_EXP - 1; ++i)
    {
        last = step(&follow, 0, 0);
        assert(follow.state != LINE_LOST);
        if (i < EDGE_FIRST_LEG_TICKS_EXP)
        {
            assert(last.right_q8 > last.left_q8);
            saw_left = 1;
        }
        if (last.left_q8 > last.right_q8) saw_right = 1;
    }
    assert(saw_left && saw_right);
    last = step(&follow, 0, 0);
    assert(follow.state == LINE_LOST && last.left_q8 == 0 && last.right_q8 == 0);

    /* 3. Exact 22 cm (~1300 counts @ 0.17 mm/count) distance limit for center and edge. */
    LineFollow_Reset(&follow);
    step(&follow, center, 0);
    for (i = 0; i < 65; ++i) step(&follow, 0, 20);
    assert(follow.state == LINE_LOST);
    assert(follow.lost_distance >= 1300);
    assert(follow.lost_ticks * LINE_PERIOD_MS < 2200);

    LineFollow_Reset(&follow);
    for (i = 0; i < 10; ++i) step(&follow, edge, 0);
    for (i = 0; i < 65; ++i) step(&follow, 0, 20);
    assert(follow.state == LINE_LOST);
    assert(follow.lost_distance >= 1300);
    assert(follow.lost_ticks * LINE_PERIOD_MS < 2400);

    /* 4. Immediate reacquisition on center or strong edge hit during search. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 40; ++i) step(&follow, center, BASE);
    for (i = 0; i < 30; ++i) step(&follow, 0, 4);
    assert(follow.state == LINE_SEARCHING);
    step(&follow, center, 4);
    assert(follow.state == LINE_TRACKING && follow.lost_ticks == 0);

    /* 5. Strong edge hit during deep search reacquires immediately without delay. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 40; ++i) step(&follow, center, BASE);
    for (i = 0; i < 30; ++i) step(&follow, 0, 4);
    assert(follow.state == LINE_SEARCHING);
    recovery_speed = follow.speed_q8;
    step(&follow, edge, 4);
    assert(follow.state == LINE_TRACKING && follow.lost_ticks == 0);
    assert(follow.speed_q8 - recovery_speed <= LINE_SPEED_UNIT / 8);
    assert(recovery_speed - follow.speed_q8 <= LINE_SPEED_UNIT / 2);

    /* 6. Repeated 3/10 soft-vote chatter off-track must still terminate in LINE_LOST. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 20; ++i) step(&follow, center, 0);
    for (i = 0; i < CENTER_LOST_TICKS_EXP; ++i)
    {
        last = step(&follow, soft_center, 0);
    }
    assert(follow.state == LINE_LOST && last.left_q8 == 0 && last.right_q8 == 0);

    LineFollow_Reset(&follow);
    for (i = 0; i < 20; ++i) step(&follow, edge, 0);
    for (i = 0; i < EDGE_LOST_TICKS_EXP; ++i)
    {
        last = step(&follow, soft_edge, 0);
    }
    assert(follow.state == LINE_LOST && last.left_q8 == 0 && last.right_q8 == 0);
}

static void replay_split_and_edge_guard(void)
{
    const uint64_t center = steady_votes(0xE7);                   /* X4+X5 */
    const uint64_t center_plus_left_border = steady_votes(0xE6);  /* X1+X4+X5 */
    const uint64_t center_plus_right_border = steady_votes(0x67); /* X4+X5+X8 */
    const uint64_t split_3grp = steady_votes(0x66);               /* X1 + X4+X5 + X8 */
    const uint64_t split_2grp = steady_votes(0xDB);               /* X3 + X6 (-85 / +85) */
    const uint64_t mid_left = steady_votes(0xFB);                 /* X3 (-85) */
    const uint64_t mid_right = steady_votes(0xDF);                /* X6 (+85) */
    const uint64_t far_left = steady_votes(0xFE);                 /* X1 (-200) */
    LineFollow follow;
    LineTargets target;
    int i;

    /* Center + outer border glitch stays locked on center (pos == 0). */
    LineFollow_Reset(&follow);
    for (i = 0; i < 20; ++i) step_cfg(&follow, center, COMP_BASE, COMP_GAIN, 0);
    target = step_cfg(&follow, center_plus_left_border, COMP_BASE, COMP_GAIN, 0);
    assert(follow.state == LINE_TRACKING);
    assert(follow.position == 0);
    assert(target.left_q8 == target.right_q8);
    target = step_cfg(&follow, center_plus_right_border, COMP_BASE, COMP_GAIN, 0);
    assert(follow.state == LINE_TRACKING);
    assert(follow.position == 0);
    assert(target.left_q8 == target.right_q8);

    /* Split (X1 + X4+X5 + X8) selects center group when last_position == 0. */
    for (i = 0; i < 120; ++i) step_cfg(&follow, center, COMP_BASE, COMP_GAIN, 0);
    target = step_cfg(&follow, split_3grp, COMP_BASE, COMP_GAIN, 0);
    assert(follow.state == LINE_TRACKING);
    assert(follow.position == 0);
    assert(follow.speed_q8 < COMP_BASE * LINE_SPEED_UNIT);

    /* Split (X3 + X6) tracks the branch closest to last_position. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 20; ++i) step_cfg(&follow, mid_left, COMP_BASE, COMP_GAIN, 0);
    step_cfg(&follow, split_2grp, COMP_BASE, COMP_GAIN, 0);
    assert(follow.last_position == -85);
    assert(follow.steer_q8 < 0);

    LineFollow_Reset(&follow);
    for (i = 0; i < 20; ++i) step_cfg(&follow, mid_right, COMP_BASE, COMP_GAIN, 0);
    step_cfg(&follow, split_2grp, COMP_BASE, COMP_GAIN, 0);
    assert(follow.last_position == 85);
    assert(follow.steer_q8 > 0);

    /* Weak (< 2.5ms = 15/50) 1-tick outer-edge spike from steady center caps
       last_position at +/-100 and sets edge_confirm; solid (50/50) outer hit
       reacts immediately as a real sharp turn. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 20; ++i) step_cfg(&follow, center, COMP_BASE, COMP_GAIN, 0);
    step_cfg(&follow, soft_votes_for_mask(0x01, 15), COMP_BASE, COMP_GAIN, 0);
    assert(follow.edge_confirm == 1);
    assert(follow.last_position == -100);
    step_cfg(&follow, center, COMP_BASE, COMP_GAIN, 0);
    assert(follow.edge_confirm == 0);
    assert(follow.last_position == 0);
    for (i = 0; i < 10; ++i) step_cfg(&follow, center, COMP_BASE, COMP_GAIN, 0);
    step_cfg(&follow, far_left, COMP_BASE, COMP_GAIN, 0);
    assert(follow.edge_confirm == 0);
    assert(follow.last_position == -200);
}

static void replay_outer_cap_slew_invariant(void)
{
    const uint64_t center = steady_votes(0xE7);
    uint64_t probe_votes[3];
    const int bases[3] = {16, 15, 14};
    const int gains[3] = {80, 40, 80};
    int c;

    probe_votes[0] = steady_votes(0xFD); /* X2 */
    probe_votes[1] = steady_votes(0xFB); /* X3 */
    probe_votes[2] = steady_votes(0xFE); /* X1 */

    for (c = 0; c < 3; ++c)
    {
        LineFollow follow;
        int i;

        LineFollow_Reset(&follow);
        for (i = 0; i < 100; ++i)
        {
            step_cfg(&follow, probe_votes[c], bases[c], gains[c], 0);
        }
        for (i = 0; i < 40; ++i)
        {
            step_cfg(&follow, center, bases[c], gains[c], 0);
        }
    }
}

/* WHEELTEC 2WD chassis model: W = 119.2 mm, ahead = 115.0 mm, 0.17 mm/count, 45 ms lag. */
typedef struct
{
    double x;
    double y;
    double yaw;
    double left_mm_s;
    double right_mm_s;
    double count_remainder;
} Car;

static int advance(Car *car, LineTargets target)
{
    const double seconds_per_tick = LINE_PERIOD_MS / 1000.0;
    const double mm_per_count = 0.17;
    const double track_width_mm = 119.2;
    const double speed_per_q8 = mm_per_count / (seconds_per_tick * LINE_SPEED_UNIT);
    double distance;
    int counts;

    car->left_mm_s += (target.left_q8 * speed_per_q8 - car->left_mm_s) / 9.0;
    car->right_mm_s += (target.right_q8 * speed_per_q8 - car->right_mm_s) / 9.0;
    distance = (car->left_mm_s + car->right_mm_s) / 2.0 * seconds_per_tick;
    car->yaw += (car->left_mm_s - car->right_mm_s) * seconds_per_tick / track_width_mm;
    car->x += distance * cos(car->yaw);
    car->y += distance * sin(car->yaw);
    car->count_remainder += distance / mm_per_count;
    counts = (int)car->count_remainder;
    car->count_remainder -= counts;
    return counts;
}

typedef enum
{
    SEG_LINE,
    SEG_ARC
} SegmentKind;

typedef struct
{
    SegmentKind kind;
    double x0;
    double y0;
    double x1;
    double y1;
    double cx;
    double cy;
    double radius;
    double a0;
    double sweep;
    double half_width;
} TrackSegment;

typedef struct
{
    TrackSegment segs[TRACK_MAX_SEGMENTS];
    int count;
    double cur_x;
    double cur_y;
    double cur_heading;
} Track;

static void track_init(Track *track, double x0, double y0, double heading)
{
    memset(track, 0, sizeof(*track));
    track->cur_x = x0;
    track->cur_y = y0;
    track->cur_heading = heading;
}

static void track_add_line(Track *track, double length, double half_width)
{
    TrackSegment *seg;

    assert(track->count < TRACK_MAX_SEGMENTS);
    seg = &track->segs[track->count++];
    seg->kind = SEG_LINE;
    seg->x0 = track->cur_x;
    seg->y0 = track->cur_y;
    seg->x1 = track->cur_x + length * cos(track->cur_heading);
    seg->y1 = track->cur_y + length * sin(track->cur_heading);
    seg->half_width = half_width;
    track->cur_x = seg->x1;
    track->cur_y = seg->y1;
}

static void track_add_line_abs(Track *track, double x0, double y0,
                               double x1, double y1, double half_width)
{
    TrackSegment *seg;

    assert(track->count < TRACK_MAX_SEGMENTS);
    seg = &track->segs[track->count++];
    seg->kind = SEG_LINE;
    seg->x0 = x0;
    seg->y0 = y0;
    seg->x1 = x1;
    seg->y1 = y1;
    seg->half_width = half_width;
}

/* turn_angle > 0 turns right (+yaw/+y); turn_angle < 0 turns left (-yaw/-y). */
static void track_add_arc(Track *track, double radius, double turn_angle, double half_width)
{
    TrackSegment *seg;
    double s = sin(track->cur_heading);
    double c = cos(track->cur_heading);

    assert(track->count < TRACK_MAX_SEGMENTS);
    seg = &track->segs[track->count++];
    seg->kind = SEG_ARC;
    seg->radius = radius;
    seg->sweep = turn_angle;
    seg->half_width = half_width;
    if (turn_angle >= 0.0)
    {
        seg->cx = track->cur_x - radius * s;
        seg->cy = track->cur_y + radius * c;
        seg->a0 = track->cur_heading - PI_VAL * 0.5;
    }
    else
    {
        seg->cx = track->cur_x + radius * s;
        seg->cy = track->cur_y - radius * c;
        seg->a0 = track->cur_heading + PI_VAL * 0.5;
    }
    track->cur_heading += turn_angle;
    track->cur_x = seg->cx + radius * cos(seg->a0 + seg->sweep);
    track->cur_y = seg->cy + radius * sin(seg->a0 + seg->sweep);
}

static double wrap_pi(double angle)
{
    while (angle > PI_VAL) angle -= 2.0 * PI_VAL;
    while (angle < -PI_VAL) angle += 2.0 * PI_VAL;
    return angle;
}

static double segment_distance(const TrackSegment *seg, double px, double py)
{
    if (seg->kind == SEG_LINE)
    {
        double dx = seg->x1 - seg->x0;
        double dy = seg->y1 - seg->y0;
        double len2 = dx * dx + dy * dy;
        double t = (len2 > 0.0) ? ((px - seg->x0) * dx + (py - seg->y0) * dy) / len2 : 0.0;
        double cx;
        double cy;

        if (t < 0.0) t = 0.0;
        if (t > 1.0) t = 1.0;
        cx = seg->x0 + t * dx;
        cy = seg->y0 + t * dy;
        return sqrt((px - cx) * (px - cx) + (py - cy) * (py - cy));
    }
    else
    {
        double mid = seg->a0 + 0.5 * seg->sweep;
        double ang = atan2(py - seg->cy, px - seg->cx);
        double rel = wrap_pi(ang - mid);
        double x0 = seg->cx + seg->radius * cos(seg->a0);
        double y0 = seg->cy + seg->radius * sin(seg->a0);
        double x1 = seg->cx + seg->radius * cos(seg->a0 + seg->sweep);
        double y1 = seg->cy + seg->radius * sin(seg->a0 + seg->sweep);
        double d0;
        double d1;

        if (fabs(rel) <= 0.5 * fabs(seg->sweep))
        {
            double r = sqrt((px - seg->cx) * (px - seg->cx) + (py - seg->cy) * (py - seg->cy));
            return fabs(r - seg->radius);
        }
        d0 = sqrt((px - x0) * (px - x0) + (py - y0) * (py - y0));
        d1 = sqrt((px - x1) * (px - x1) + (py - y1) * (py - y1));
        return d0 < d1 ? d0 : d1;
    }
}

static double track_min_distance(const Track *track, double px, double py)
{
    double best = 1e9;
    int i;

    for (i = 0; i < track->count; ++i)
    {
        double d = segment_distance(&track->segs[i], px, py);
        if (d < best) best = d;
    }
    return best;
}

static double sensor_track_distance(const Car *car, const Track *track)
{
    const double ahead = 115.0;
    double sx = car->x + ahead * cos(car->yaw);
    double sy = car->y + ahead * sin(car->yaw);
    return track_min_distance(track, sx, sy);
}

static uint8_t read_probes_track(const Car *car, const Track *track)
{
    const double ahead = 115.0;
    const double pitch = 10.0;
    double sin_yaw = sin(car->yaw);
    double cos_yaw = cos(car->yaw);
    uint8_t white = LINE_ALL_WHITE;
    int probe;

    for (probe = 0; probe < LINE_SENSOR_COUNT; ++probe)
    {
        double offset = (probe - 3.5) * pitch;
        double px = car->x + ahead * cos_yaw - offset * sin_yaw;
        double py = car->y + ahead * sin_yaw + offset * cos_yaw;
        int i;

        for (i = 0; i < track->count; ++i)
        {
            if (segment_distance(&track->segs[i], px, py) <= track->segs[i].half_width)
            {
                white &= (uint8_t)~(1u << probe);
                break;
            }
        }
    }
    return white;
}

typedef struct
{
    int elapsed_ms;
    double mean_lat_err;
    double max_lat_err;
    int steer_reversals;
} RunMetrics;

static void replay_inter_probe_gap(double offset, int moving, double width_mm,
                                   int base, int gain, int max_ms)
{
    Car car = {0};
    Track track;
    const uint64_t center = steady_votes(0xE7);
    LineFollow follow;
    LineTargets target = {0, 0};
    int reacquired = 0;
    int tick;
    int travel;

    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 3000.0, width_mm * 0.5);

    LineFollow_Reset(&follow);
    car.y = offset;
    if (moving)
    {
        car.left_mm_s = car.right_mm_s = base * 34.0;
        for (tick = 0; tick < 40; ++tick)
        {
            target = step_cfg(&follow, center, base, gain, base);
        }
    }
    if (width_mm < 10.0)
    {
        assert(read_probes_track(&car, &track) == LINE_ALL_WHITE);
    }
    for (tick = 0; tick < 500; ++tick)
    {
        travel = advance(&car, target);
        target = step_cfg(&follow, steady_votes(read_probes_track(&car, &track)),
                          base, gain, travel);
        assert(follow.state != LINE_LOST);
        if (!reacquired && follow.state == LINE_TRACKING) reacquired = tick + 1;
    }
    printf("Gap %+5.1f mm, w=%4.0f mm, %s (B=%d): reacquired in %3d ms, final_y=%+.2f mm\n",
           offset, width_mm, moving ? "moving" : "start ", base,
           reacquired * LINE_PERIOD_MS, car.y);
    assert(reacquired > 0 && reacquired * LINE_PERIOD_MS < max_ms);
    assert(fabs(car.y) < 6.5);
}

static void replay_curved_inter_probe_gap(int direction, double width_mm,
                                          double initial_offset, int base, int gain)
{
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    int tick;
    int saw_gap = 0;
    double max_err = 0.0;
    double curve_max_err = 0.0;

    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 250.0, width_mm * 0.5);
    track_add_arc(&track, 250.0, direction * PI_VAL * 0.5, width_mm * 0.5);
    track_add_line(&track, 400.0, width_mm * 0.5);

    LineFollow_Reset(&follow);
    car.y = initial_offset;
    for (tick = 0; tick < 2400 && car.y * direction < 450.0; ++tick)
    {
        int travel = advance(&car, target);
        uint8_t white = read_probes_track(&car, &track);
        double err;

        if (white == LINE_ALL_WHITE) saw_gap = 1;
        target = step_cfg(&follow, steady_votes(white), base, gain, travel);
        assert(follow.state != LINE_LOST);
        err = sensor_track_distance(&car, &track);
        if (err > max_err) max_err = err;
        if (car.x >= 200.0 && err > curve_max_err) curve_max_err = err;
    }
    printf("Curved gap %s (w=%.0f mm, off=%+.0f mm, B=%d): exit=%d ms, saw_gap=%d, max_err=%.2f mm, curve_err=%.2f mm\n",
           direction < 0 ? "Left " : "Right", width_mm, initial_offset,
           base, tick * LINE_PERIOD_MS, saw_gap, max_err, curve_max_err);
    assert(saw_gap);
    assert(car.y * direction >= 450.0);
    assert(curve_max_err < 30.0);
}

static RunMetrics replay_bend_cfg(int direction, int base, int gain)
{
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    RunMetrics m = {0, 0.0, 0.0, 0};
    double sum_err = 0.0;
    int prev_sign = 0;
    int tick;

    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 400.0, 5.0);
    track_add_arc(&track, 250.0, direction * PI_VAL * 0.5, 5.0);
    track_add_line(&track, 400.0, 5.0);

    LineFollow_Reset(&follow);
    for (tick = 0; tick < 2400 && car.y * direction < 450.0; ++tick)
    {
        int travel = advance(&car, target);
        double err;
        int cur_sign;

        target = step_cfg(&follow, steady_votes(read_probes_track(&car, &track)),
                          base, gain, travel);
        assert(follow.state != LINE_LOST);
        err = sensor_track_distance(&car, &track);
        sum_err += err;
        if (err > m.max_lat_err) m.max_lat_err = err;

        if (follow.steer_q8 > STEER_IN_STEP_Q8) cur_sign = 1;
        else if (follow.steer_q8 < -STEER_IN_STEP_Q8) cur_sign = -1;
        else cur_sign = 0;
        if (cur_sign != 0 && prev_sign != 0 && cur_sign != prev_sign)
        {
            ++m.steer_reversals;
        }
        if (cur_sign != 0) prev_sign = cur_sign;
    }
    m.elapsed_ms = tick * LINE_PERIOD_MS;
    m.mean_lat_err = sum_err / tick;
    printf("%s 250 mm bend (B=%2d, G=%2d): exit=%4d ms, mean_err=%.2f mm, max_err=%.2f mm, rev=%d\n",
           direction < 0 ? "Left " : "Right", base, gain,
           m.elapsed_ms, m.mean_lat_err, m.max_lat_err, m.steer_reversals);
    assert(car.y * direction >= 450.0);
    assert(fabs(car.x - 650.0) < 35.0);
    assert(m.max_lat_err < 25.0);
    assert(m.mean_lat_err < 12.0);
    return m;
}

static void replay_edge_noise_immunity(uint8_t spike_white, int base, int gain)
{
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    double max_lat_err = 0.0;
    int tick;

    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 2000.0, 5.0);

    LineFollow_Reset(&follow);
    for (tick = 0; tick < 300; ++tick)
    {
        int travel = advance(&car, target);
        uint64_t votes;
        double err;

        if (tick == 100)
        {
            uint8_t black_mask = (uint8_t)((~spike_white) & LINE_ALL_WHITE);
            votes = soft_votes_for_mask(black_mask, 15);
        }
        else
        {
            votes = steady_votes(read_probes_track(&car, &track));
        }

        target = step_cfg(&follow, votes, base, gain, travel);
        assert(follow.state != LINE_LOST);
        if (tick == 100)
        {
            assert(follow.edge_confirm == 1);
            assert(abs(follow.last_position) <= 100);
        }
        err = fabs(car.y);
        if (err > max_lat_err) max_lat_err = err;
    }
    printf("Edge 1-tick spike (0x%02X, B=%2d): max_err=%.2f mm, final_y=%+.2f mm\n",
           spike_white, base, max_lat_err, car.y);
    assert(max_lat_err < 12.0);
    assert(fabs(car.y) < 2.0);
}

static void replay_hairpin_180(double radius, int direction, int base, int gain)
{
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    double sum_err = 0.0;
    double max_err = 0.0;
    int tick;

    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 300.0, 5.0);
    track_add_arc(&track, radius, direction * PI_VAL, 5.0);
    track_add_line(&track, 350.0, 5.0);

    LineFollow_Reset(&follow);
    for (tick = 0; tick < 3600 && !(car.x < 50.0 && fabs(car.y - direction * 2.0 * radius) < 80.0); ++tick)
    {
        int travel = advance(&car, target);
        double err;

        target = step_cfg(&follow, steady_votes(read_probes_track(&car, &track)),
                          base, gain, travel);
        assert(follow.state != LINE_LOST);
        err = sensor_track_distance(&car, &track);
        sum_err += err;
        if (err > max_err) max_err = err;
    }
    printf("Hairpin R=%.0f mm %s (B=%2d): exit=%4d ms, mean_err=%.2f mm, max_err=%.2f mm\n",
           radius, direction < 0 ? "Left " : "Right", base,
           tick * LINE_PERIOD_MS, sum_err / tick, max_err);
    assert(car.x < 50.0);
    assert(fabs(fabs(wrap_pi(car.yaw)) - PI_VAL) < 0.25);
    assert(max_err < 35.0);
}

static void replay_reverse_s_bends(int base, int gain)
{
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    double sum_err = 0.0;
    double max_err = 0.0;
    int tick;
    int prev_yaw_sign = 0;
    int inflections = 0;

    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 250.0, 5.0);
    track_add_arc(&track, 200.0, -PI_VAL * 0.5, 5.0);
    track_add_arc(&track, 200.0,  PI_VAL * 0.5, 5.0);
    track_add_arc(&track, 200.0, -PI_VAL * 0.5, 5.0);
    track_add_line(&track, 300.0, 5.0);

    LineFollow_Reset(&follow);
    for (tick = 0; tick < 4500 && car.y > -750.0; ++tick)
    {
        int travel = advance(&car, target);
        double err;
        int steer_sign;

        target = step_cfg(&follow, steady_votes(read_probes_track(&car, &track)),
                          base, gain, travel);
        assert(follow.state != LINE_LOST);
        err = sensor_track_distance(&car, &track);
        sum_err += err;
        if (err > max_err) max_err = err;

        steer_sign = (follow.steer_q8 > STEER_IN_STEP_Q8) ? 1 :
                     (follow.steer_q8 < -STEER_IN_STEP_Q8 ? -1 : 0);
        if (steer_sign != 0 && prev_yaw_sign != 0 && steer_sign != prev_yaw_sign)
        {
            ++inflections;
        }
        if (steer_sign != 0) prev_yaw_sign = steer_sign;
    }
    printf("Reverse S-bend R=200 (B=%2d): exit=%4d ms, mean_err=%.2f mm, max_err=%.2f mm, rev=%d\n",
           base, tick * LINE_PERIOD_MS, sum_err / tick, max_err, inflections);
    assert(car.y <= -750.0);
    assert(max_err < 30.0);
    assert(sum_err / tick < 15.0);
    assert(inflections <= 4);
}

static void replay_t_junction_and_y_fork(int base, int gain)
{
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    double max_err = 0.0;
    int saw_wide = 0;
    int tick;

    /* T-junctions: straight line with two perpendicular 12 mm crossbars (5-probe wide marks). */
    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 850.0, 5.0);
    track_add_line_abs(&track, 220.0, -80.0, 220.0, 80.0, 6.0);
    track_add_line_abs(&track, 520.0, -80.0, 520.0, 80.0, 6.0);

    LineFollow_Reset(&follow);
    for (tick = 0; tick < 1600 && car.x < 720.0; ++tick)
    {
        int travel = advance(&car, target);
        uint8_t white = read_probes_track(&car, &track);

        if (white == 0x00) saw_wide = 1;
        target = step_cfg(&follow, steady_votes(white), base, gain, travel);
        assert(follow.state != LINE_LOST);
        if (fabs(car.y) > max_err) max_err = fabs(car.y);
    }
    assert(saw_wide);
    assert(car.x >= 720.0);
    assert(max_err < 6.0 && fabs(car.yaw) < 0.05);
    printf("T-junction crossing (B=%2d): exit=%4d ms, max_lat=%.2f mm, final_yaw=%.3f rad\n",
           base, tick * LINE_PERIOD_MS, max_err, car.yaw);

    /* Y-branch fork: (a) straight + 25 deg side branch; (b) curved entry into +-22 deg Y-fork. */
    {
        Track side_branch_track;
        Track main_line;
        int saw_split = 0;

        track_init(&side_branch_track, 0.0, 0.0, 0.0);
        track_add_line(&side_branch_track, 850.0, 5.0);
        track_add_line_abs(&side_branch_track, 260.0, 0.0,
                           260.0 + 700.0 * cos(25.0 * PI_VAL / 180.0),
                           700.0 * sin(25.0 * PI_VAL / 180.0), 5.0);

        track_init(&main_line, 0.0, 0.0, 0.0);
        track_add_line(&main_line, 850.0, 5.0);

        memset(&car, 0, sizeof(car));
        LineFollow_Reset(&follow);
        target.left_q8 = target.right_q8 = 0;
        max_err = 0.0;
        for (tick = 0; tick < 1600 && car.x < 550.0; ++tick)
        {
            int travel = advance(&car, target);
            uint8_t white = read_probes_track(&car, &side_branch_track);
            double err;

            if (count_black_groups(white) > 1)
            {
                saw_split = 1;
            }
            target = step_cfg(&follow, steady_votes(white), base, gain, travel);
            assert(follow.state != LINE_LOST);
            err = sensor_track_distance(&car, &side_branch_track);
            if (err > max_err) max_err = err;
        }
        (void)main_line;
        printf("Y-fork main+25deg (B=%2d): exit=%4d ms, saw_split=%d, max_err=%.2f mm, final_y=%+.1f mm\n",
               base, tick * LINE_PERIOD_MS, saw_split, max_err, car.y);
        assert(car.x >= 550.0);
        assert(max_err < 18.0);
    }

    {
        double curve_dirs[2] = {-1.0, 1.0};
        int idx;
        double branch_angle = 22.0 * PI_VAL / 180.0;
        double entry_turn = 10.0 * PI_VAL / 180.0;

        for (idx = 0; idx < 2; ++idx)
        {
            double bdir = curve_dirs[idx];
            Track chosen_branch;
            double fork_x;
            double fork_y;
            double fork_h;
            int saw_split = 0;

            track_init(&track, 0.0, 0.0, 0.0);
            track_add_line(&track, 120.0, 5.0);
            track_add_arc(&track, 350.0, bdir * entry_turn, 5.0);
            fork_x = track.cur_x;
            fork_y = track.cur_y;
            fork_h = track.cur_heading;
            track_add_line_abs(&track, fork_x, fork_y,
                               fork_x + 700.0 * cos(fork_h - branch_angle),
                               fork_y + 700.0 * sin(fork_h - branch_angle), 5.0);
            track_add_line_abs(&track, fork_x, fork_y,
                               fork_x + 700.0 * cos(fork_h + branch_angle),
                               fork_y + 700.0 * sin(fork_h + branch_angle), 5.0);

            track_init(&chosen_branch, 0.0, 0.0, 0.0);
            track_add_line(&chosen_branch, 120.0, 5.0);
            track_add_arc(&chosen_branch, 350.0, bdir * entry_turn, 5.0);
            track_add_line_abs(&chosen_branch, fork_x, fork_y,
                               fork_x + 700.0 * cos(fork_h + bdir * branch_angle),
                               fork_y + 700.0 * sin(fork_h + bdir * branch_angle), 5.0);

            memset(&car, 0, sizeof(car));
            LineFollow_Reset(&follow);
            target.left_q8 = target.right_q8 = 0;
            max_err = 0.0;

            for (tick = 0; tick < 1600 && car.x < 520.0; ++tick)
            {
                int travel = advance(&car, target);
                uint8_t white = read_probes_track(&car, &track);
                double err;

                if (count_black_groups(white) > 1)
                {
                    saw_split = 1;
                }
                target = step_cfg(&follow, steady_votes(white), base, gain, travel);
                assert(follow.state != LINE_LOST);
                err = sensor_track_distance(&car, &track);
                if (err > max_err) max_err = err;
            }
            (void)chosen_branch;
            printf("Y-fork %s entry (B=%2d): exit=%4d ms, saw_split=%d, max_err=%.2f mm, final_y=%+.1f mm\n",
                   bdir < 0.0 ? "Left " : "Right", base, tick * LINE_PERIOD_MS,
                   saw_split, max_err, car.y);
            assert(saw_split);
            assert(car.x >= 520.0);
            assert(fabs(car.y) > 40.0);
            assert(max_err < 28.0);
        }
    }
}

static void replay_y_fork_main_perturbed(int base, int gain)
{
    struct
    {
        double y0;
        double yaw0;
    } cases[10] = {
        {-5.0,  0.00},
        {-3.0,  0.00},
        {-0.5,  0.00},
        { 0.5,  0.00},
        { 3.0,  0.00},
        { 5.0,  0.00},
        { 0.0, -0.03},
        { 0.0,  0.03},
        {-3.0, -0.03},
        { 3.0,  0.03}
    };
    Track side_branch_track;
    Track main_line;
    double worst_y = 0.0;
    double worst_err = 0.0;
    int c;

    track_init(&side_branch_track, 0.0, 0.0, 0.0);
    track_add_line(&side_branch_track, 850.0, 5.0);
    track_add_line_abs(&side_branch_track, 260.0, 0.0,
                       260.0 + 700.0 * cos(25.0 * PI_VAL / 180.0),
                       700.0 * sin(25.0 * PI_VAL / 180.0), 5.0);

    track_init(&main_line, 0.0, 0.0, 0.0);
    track_add_line(&main_line, 850.0, 5.0);

    for (c = 0; c < 10; ++c)
    {
        Car car = {0};
        LineFollow follow;
        LineTargets target = {0, 0};
        double max_err = 0.0;
        int tick;

        car.y = cases[c].y0;
        car.yaw = cases[c].yaw0;
        LineFollow_Reset(&follow);

        for (tick = 0; tick < 1600 && car.x < 550.0; ++tick)
        {
            int travel = advance(&car, target);
            uint8_t white = read_probes_track(&car, &side_branch_track);
            double err;

            target = step_cfg(&follow, steady_votes(white), base, gain, travel);
            assert(follow.state != LINE_LOST);
            err = sensor_track_distance(&car, &main_line);
            if (err > max_err) max_err = err;
        }
        assert(car.x >= 550.0);
        assert(max_err < 18.0);
        assert(fabs(car.y) < 10.0);
        if (fabs(car.y) > worst_y) worst_y = fabs(car.y);
        if (max_err > worst_err) worst_err = max_err;
    }
    printf("Y-fork main+25deg perturbed (10 cases, B=%2d): worst_err=%.2f mm, worst_|y|=%.2f mm\n",
           base, worst_err, worst_y);
}

static void replay_genuine_off_track_closed_loop(int base, int gain)
{
    const uint64_t center = steady_votes(0xE7);
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    int tick;
    int lost_tick = -1;

    /* 1. Center off-track: track ends at x = 350 mm. */
    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 350.0, 5.0);

    LineFollow_Reset(&follow);
    for (tick = 0; tick < 1000; ++tick)
    {
        int travel = advance(&car, target);
        target = step_cfg(&follow, steady_votes(read_probes_track(&car, &track)),
                          base, gain, travel);
        if (follow.state == LINE_LOST && lost_tick < 0)
        {
            lost_tick = tick;
            break;
        }
    }
    assert(lost_tick > 0);
    assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    for (tick = 0; tick < 20; ++tick)
    {
        target = step_cfg(&follow, center, base, gain, 0);
        assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    }

    /* 2. Edge off-track: 300 mm line followed by an impossible R = 40 mm 90 deg turn. */
    memset(&car, 0, sizeof(car));
    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 300.0, 5.0);
    track_add_arc(&track, 40.0, PI_VAL * 0.5, 5.0);

    LineFollow_Reset(&follow);
    target.left_q8 = target.right_q8 = 0;
    lost_tick = -1;
    for (tick = 0; tick < 1200; ++tick)
    {
        int travel = advance(&car, target);
        target = step_cfg(&follow, steady_votes(read_probes_track(&car, &track)),
                          base, gain, travel);
        if (follow.state == LINE_LOST && lost_tick < 0)
        {
            lost_tick = tick;
            break;
        }
    }
    assert(lost_tick > 0);
    assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    for (tick = 0; tick < 20; ++tick)
    {
        target = step_cfg(&follow, center, base, gain, 0);
        assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    }
    printf("Genuine off-track LINE_LOST (B=%2d): center & edge latched cleanly\n", base);
}

static void replay_straight_and_lag_stability(int base, int gain)
{
    const double dt = LINE_PERIOD_MS / 1000.0;
    const double ahead = 115.0;
    const double track_width = 119.2;
    struct
    {
        const char *name;
        double pitch;
        double width;
        double mpc;
        double tau_ms;
        int delay_ticks;
        double bias_r;
        double y0;
        double yaw0;
    } cases[4] = {
        {"straight p10 w10 t45",  10.0, 10.0, 0.17,  45.0, 0, 1.00, 8.0, 0.05},
        {"straight p10 w15 t90",  10.0, 15.0, 0.17,  90.0, 2, 1.03, 8.0, 0.05},
        {"straight p12 w12 t90",  12.0, 12.0, 0.25,  90.0, 2, 1.03, 8.0, 0.05},
        {"straight p12 w18 t100", 12.0, 18.0, 0.25, 100.0, 3, 1.04, 10.0, 0.08}
    };
    int c;

    for (c = 0; c < 4; ++c)
    {
        LineFollow follow;
        LineTargets target = {0, 0};
        SpeedPID pidL;
        SpeedPID pidR;
        double x = 0.0;
        double y = cases[c].y0;
        double yaw = cases[c].yaw0;
        double vl = 0.0;
        double vr = 0.0;
        double qL[8] = {0};
        double qR[8] = {0};
        int qi = 0;
        double remL = 0.0;
        double remR = 0.0;
        double alpha = LINE_PERIOD_MS / cases[c].tau_ms;
        double spd_per_cnt = cases[c].mpc / dt;
        double late_max = 0.0;
        int prev_sgn = 0;
        int rev = 0;
        int tick;

        LineFollow_Reset(&follow);
        SpeedPID_Init(&pidL, 24.0f, 5.0f, 7000);
        SpeedPID_Init(&pidR, 24.0f, 5.0f, 7000);

        for (tick = 0; tick < 800; ++tick)
        {
            int cntL;
            int cntR;
            int outL;
            int outR;
            double effL;
            double effR;
            double cmdL;
            double cmdR;
            int ridx;
            double dist;
            uint8_t white = LINE_ALL_WHITE;
            double sy = sin(yaw);
            double cy = cos(yaw);
            double nose_y;
            int p;
            int sgn;

            remL += (vl * dt) / cases[c].mpc;
            remR += (vr * dt) / cases[c].mpc;
            cntL = (int)remL;
            remL -= cntL;
            cntR = (int)remR;
            remR -= cntR;

            pidL.target = (float)target.left_q8 / LINE_SPEED_UNIT;
            pidR.target = (float)target.right_q8 / LINE_SPEED_UNIT;
            outL = SpeedPID_Update(&pidL, cntL);
            outR = SpeedPID_Update(&pidR, cntR);
            effL = (outL > 700) ? (outL - 700) / 290.0 : 0.0;
            effR = (outR > 700) ? (outR - 700) / 290.0 : 0.0;

            qL[qi] = effL * spd_per_cnt;
            qR[qi] = effR * spd_per_cnt * cases[c].bias_r;
            ridx = (qi - cases[c].delay_ticks + 8) % 8;
            cmdL = qL[ridx];
            cmdR = qR[ridx];
            qi = (qi + 1) % 8;

            vl += (cmdL - vl) * alpha;
            vr += (cmdR - vr) * alpha;
            dist = 0.5 * (vl + vr) * dt;
            yaw += (vl - vr) * dt / track_width;
            x += dist * cos(yaw);
            y += dist * sin(yaw);
            (void)x;

            for (p = 0; p < LINE_SENSOR_COUNT; ++p)
            {
                double off = (p - 3.5) * cases[c].pitch;
                double py = y + ahead * sy + off * cy;
                if (fabs(py) <= cases[c].width * 0.5)
                {
                    white &= (uint8_t)~(1u << p);
                }
            }

            target = step_cfg(&follow, steady_votes(white), base, gain, (cntL + cntR) / 2);
            assert(follow.state != LINE_LOST);
            nose_y = fabs(y + ahead * sin(yaw));
            if (tick >= 200 && nose_y > late_max) late_max = nose_y;

            sgn = (follow.steer_q8 > STEER_IN_STEP_Q8) ? 1 :
                  (follow.steer_q8 < -STEER_IN_STEP_Q8 ? -1 : 0);
            if (sgn && prev_sgn && sgn != prev_sgn) ++rev;
            if (sgn) prev_sgn = sgn;
        }
        printf("Stability %-22s (B=%2d): late_max=%.1f mm, rev=%d\n",
               cases[c].name, base, late_max, rev);
        if (cases[c].mpc <= 0.20)
        {
            assert(rev <= 2);
            assert(late_max < 13.0);
        }
        else
        {
            assert(rev <= 6);
            assert(late_max < 19.0);
        }
    }
}

static void replay_sluggish_intermittent_sensor(void)
{
    LineSampler sampler;
    LineFollow follow;
    int tick;
    int s;

    /* Simulate a sluggish sensor that only pulls LOW during the first 1.5ms
       (15/50 samples) of every 5ms tick and drops back white for 3.5ms.
       The old 1ms overwritten window missed this 100% of the time. */
    LineSampler_Reset(&sampler);
    LineFollow_Reset(&follow);
    for (tick = 0; tick < 60; ++tick)
    {
        uint64_t votes;
        for (s = 0; s < LINE_WINDOW_SAMPLES; ++s)
        {
            LineSampler_Sample(&sampler, (s < 15) ? 0xE7 : LINE_ALL_WHITE);
        }
        votes = LineSampler_Take(&sampler);
        step_cfg(&follow, votes, COMP_BASE, COMP_GAIN, COMP_BASE);
        assert(follow.state == LINE_TRACKING);
        assert(follow.lost_ticks == 0);
        assert(follow.position == 0);
    }
    printf("Sluggish 15/50 (first 1.5ms) sensor: continuous LINE_TRACKING verified\n");
}

static void replay_blind_dropout_in_turn(int direction)
{
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    int tick;
    int blind_ticks = 0;
    int saw_blind = 0;
    double max_err = 0.0;

    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 300.0, 5.0);
    track_add_arc(&track, 250.0, direction * PI_VAL * 0.5, 5.0);
    track_add_line(&track, 400.0, 5.0);

    LineFollow_Reset(&follow);
    for (tick = 0; tick < 2400 && car.y * direction < 450.0; ++tick)
    {
        int travel = advance(&car, target);
        uint8_t white = read_probes_track(&car, &track);
        double err;

        /* After seeing the first curve-entry deviation, blind the sensor for
           35ms (7 ticks) starting on the next refresh. */
        if (blind_ticks > 0)
        {
            int pre_speed = follow.speed_q8;
            white = LINE_ALL_WHITE;
            --blind_ticks;
            target = step_cfg(&follow, steady_votes(white), COMP_BASE, COMP_GAIN, travel);
            /* Must brake immediately and steer into the curve rather than going straight. */
            assert(follow.speed_q8 <= pre_speed);
            assert(follow.steer_q8 * direction > 0);
        }
        else
        {
            target = step_cfg(&follow, steady_votes(white), COMP_BASE, COMP_GAIN, travel);
            if (!saw_blind && car.x >= 210.0 && white != 0xE7 && white != LINE_ALL_WHITE &&
                abs(follow.last_position) >= 75)
            {
                saw_blind = 1;
                blind_ticks = 7;
            }
        }
        assert(follow.state != LINE_LOST);
        err = sensor_track_distance(&car, &track);
        if (err > max_err) max_err = err;
    }
    assert(saw_blind);
    assert(car.y * direction >= 450.0);
    assert(max_err < 25.0);
    printf("Blind 35ms dropout in %s bend: exit=%4d ms, max_err=%.2f mm\n",
           direction < 0 ? "Left " : "Right", tick * LINE_PERIOD_MS, max_err);
}

static void replay_blind_dropout_on_return(void)
{
    const uint64_t far_right = steady_votes(0x7F);  /* X8 (+200) */
    const uint64_t mid_right = steady_votes(0xDF);  /* X6 (+85) */
    LineFollow follow;
    int pre_steer;
    int pre_speed;
    int i;

    /* Turning right (+200) then returning toward center (+85 -> pos_trend = -1),
       then sensor drops out blind for 25ms. Must brake and immediately unwind steer
       instead of holding hard right turn and over-turning past the line. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 40; ++i) step_cfg(&follow, far_right, COMP_BASE, COMP_GAIN, 4);
    for (i = 0; i < 3; ++i) step_cfg(&follow, mid_right, COMP_BASE, COMP_GAIN, 4);
    assert(follow.pos_trend < 0 && follow.last_position == 85);
    pre_steer = follow.steer_q8;
    pre_speed = follow.speed_q8;
    assert(pre_steer > STEER_IN_STEP_Q8);

    step_cfg(&follow, 0, COMP_BASE, COMP_GAIN, 4);
    assert(follow.state == LINE_GAP);
    assert(follow.speed_q8 <= pre_speed);
    assert(follow.steer_q8 < pre_steer);
    for (i = 0; i < 4; ++i) step_cfg(&follow, 0, COMP_BASE, COMP_GAIN, 4);
    assert(follow.steer_q8 == 0);
    printf("Blind dropout on return: steer unwound %d -> %d cleanly\n",
           pre_steer, follow.steer_q8);
}

static void replay_pdf_hairpin_to_right_sbend(double r_left, double r_right)
{
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    double max_err = 0.0;
    int max_lost = 0;
    int tick;

    /* Exact PDF first S-bend: straight -> tight 180 deg left hairpin -> sweeping right arc. */
    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 300.0, 5.0);
    track_add_arc(&track, r_left, -PI_VAL, 5.0);
    track_add_arc(&track, r_right, 0.75 * PI_VAL, 5.0);
    track_add_line(&track, 200.0, 5.0);

    LineFollow_Reset(&follow);
    for (tick = 0; tick < 3600 && car.y > -(2.0 * r_left + 1.3 * r_right); ++tick)
    {
        int travel = advance(&car, target);
        double err;

        target = step_cfg(&follow, steady_votes(read_probes_track(&car, &track)),
                          COMP_BASE, COMP_GAIN, travel);
        assert(follow.state != LINE_LOST);
        if (follow.lost_ticks > max_lost) max_lost = follow.lost_ticks;
        err = sensor_track_distance(&car, &track);
        if (err > max_err) max_err = err;
    }
    assert(car.y <= -(2.0 * r_left + 1.3 * r_right));
    assert(max_err < 28.0);
    printf("PDF S-bend R1=%.0f->R2=%.0f: exit=%4d ms, max_err=%.2f mm, max_lost=%d ms\n",
           r_left, r_right, tick * LINE_PERIOD_MS, max_err, max_lost * LINE_PERIOD_MS);
}

static void replay_edge_loss_sbend_reverse_sweep(void)
{
    const uint64_t far_left = steady_votes(0xFE);
    const uint64_t far_right = steady_votes(0x7F);
    LineFollow follow;
    LineTargets target;
    int i;
    int saw_reverse_right = 0;

    /* Coming out of tight left hairpin (last_position = -200), sensor goes blind
       as track bends right. After 260ms left catch, Case D must reverse sweep right
       and immediately reacquire when right probe catches the line. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 40; ++i) step_cfg(&follow, far_left, COMP_BASE, COMP_GAIN, 4);
    for (i = 0; i < EDGE_FIRST_LEG_TICKS_EXP + 20; ++i)
    {
        target = step_cfg(&follow, 0, COMP_BASE, COMP_GAIN, 3);
        assert(follow.state == LINE_SEARCHING);
        if (i >= EDGE_FIRST_LEG_TICKS_EXP && target.left_q8 > target.right_q8)
        {
            saw_reverse_right = 1;
        }
    }
    assert(saw_reverse_right);
    step_cfg(&follow, far_right, COMP_BASE, COMP_GAIN, 3);
    assert(follow.state == LINE_TRACKING && follow.lost_ticks == 0 && follow.last_position == 200);
    printf("Edge-loss S-bend reverse sweep: switched left -> right and reacquired cleanly\n");
}

static void replay_stuck_edge_sensor_failsafe(void)
{
    const uint64_t far_left = steady_votes(0xFE);
    LineFollow follow;
    LineTargets target = {0, 0};
    int i;

    /* Hardware failsafe: lone outermost probe stuck frozen on black for > 1.6s
       must stop safely instead of spinning forever in circles. */
    LineFollow_Reset(&follow);
    for (i = 0; i < STUCK_EDGE_TICKS_EXP + 5; ++i)
    {
        target = step_cfg(&follow, far_left, COMP_BASE, COMP_GAIN, 4);
        if (follow.state == LINE_LOST) break;
    }
    assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    printf("Stuck outer-edge failsafe: stopped cleanly at %d ms\n", (i + 1) * LINE_PERIOD_MS);
}

static void replay_blind_curve_trajectory_prediction(int direction)
{
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    double rem_l = 0.0;
    double rem_r = 0.0;
    double max_err = 0.0;
    int tick;
    int blind_rem = 0;
    int triggered = 0;
    int saw_pred_active = 0;

    /* Straight -> 200 mm curve; blind ALL 5 sensors for 250ms (50 ticks) mid-curve
       and verify quadratic-arc trajectory prediction guides the car across the blind zone. */
    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 260.0, 5.0);
    track_add_arc(&track, 200.0, direction * PI_VAL * 0.75, 5.0);
    track_add_line(&track, 300.0, 5.0);

    LineFollow_Reset(&follow);
    for (tick = 0; tick < 2600 && car.y * direction < 360.0; ++tick)
    {
        const double dt = LINE_PERIOD_MS / 1000.0;
        const double mpc = 0.17;
        int cnt_l;
        int cnt_r;
        int travel;
        uint8_t white;
        double err;

        travel = advance(&car, target);
        rem_l += (car.left_mm_s * dt) / mpc;
        rem_r += (car.right_mm_s * dt) / mpc;
        cnt_l = (int)rem_l;
        rem_l -= cnt_l;
        cnt_r = (int)rem_r;
        rem_r -= cnt_r;
        LineFollow_FeedOdometry(&follow, cnt_l, cnt_r);

        white = read_probes_track(&car, &track);
        if (!triggered && car.x >= 350.0 && fabs(car.yaw) >= 0.45)
        {
            triggered = 1;
            blind_rem = 50; /* 250ms complete sensor blindout mid-curve! */
        }
        if (blind_rem > 0)
        {
            white = LINE_ALL_WHITE;
            --blind_rem;
        }

        target = step_cfg(&follow, steady_votes(white), COMP_BASE, COMP_GAIN, travel);
        assert(follow.state != LINE_LOST);
        if (blind_rem > 0 && follow.pred_active) saw_pred_active = 1;
        err = sensor_track_distance(&car, &track);
        if (err > max_err) max_err = err;
    }
    assert(triggered && saw_pred_active);
    assert(car.y * direction >= 360.0);
    assert(max_err < 26.0);
    printf("Trajectory prediction 250ms blind %s curve: exit=%4d ms, max_err=%.2f mm\n",
           direction < 0 ? "Left " : "Right", tick * LINE_PERIOD_MS, max_err);
}

static void replay_extended_edge_dwell_and_prediction(int direction)
{
    Car car = {0};
    Track track;
    LineFollow follow;
    LineTargets target = {0, 0};
    double rem_l = 0.0;
    double rem_r = 0.0;
    double max_err = 0.0;
    int tick;
    int dwell_rem = 0;
    int blind_rem = 0;
    int triggered = 0;
    int pre_blind_stuck = 0;
    int saw_pred_active = 0;
    int max_pred_lost_tick = 0;
    int reacquired_tick = -1;
    int blind_end_tick = -1;

    /* Straight -> R=180 mm curve: outer probe dwells 100 ms (> 60 ms old cap)
       before a 460 ms (92-tick, > 380 ms old cap) complete blindout mid-curve. */
    track_init(&track, 0.0, 0.0, 0.0);
    track_add_line(&track, 240.0, 5.0);
    track_add_arc(&track, 180.0, direction * PI_VAL * 0.9, 5.0);
    track_add_line(&track, 250.0, 5.0);

    LineFollow_Reset(&follow);
    for (tick = 0; tick < 3000 && car.y * direction < 320.0; ++tick)
    {
        const double dt = LINE_PERIOD_MS / 1000.0;
        const double mpc = 0.17;
        int cnt_l;
        int cnt_r;
        int travel;
        uint8_t white;
        double err;

        travel = advance(&car, target);
        rem_l += (car.left_mm_s * dt) / mpc;
        rem_r += (car.right_mm_s * dt) / mpc;
        cnt_l = (int)rem_l;
        rem_l -= cnt_l;
        cnt_r = (int)rem_r;
        rem_r -= cnt_r;
        LineFollow_FeedOdometry(&follow, cnt_l, cnt_r);

        white = read_probes_track(&car, &track);
        if (!triggered && car.x >= 310.0 && fabs(car.yaw) >= 0.45)
        {
            triggered = 1;
            dwell_rem = 21; /* >= 100 ms outer-probe dwell (well > 60 ms) */
            blind_rem = 92; /* 460 ms blindout (well > 380 ms) */
        }
        if (dwell_rem > 0)
        {
            int is_last_dwell = (dwell_rem == 1);
            white = (direction < 0) ? 0xFE : 0x7F;
            --dwell_rem;
            target = step_cfg(&follow, steady_votes(white), COMP_BASE, COMP_GAIN, travel);
            if (is_last_dwell) pre_blind_stuck = follow.stuck_edge_ticks;
        }
        else if (blind_rem > 0)
        {
            white = LINE_ALL_WHITE;
            --blind_rem;
            if (blind_rem == 0) blind_end_tick = tick;
            target = step_cfg(&follow, steady_votes(white), COMP_BASE, COMP_GAIN, travel);
        }
        else
        {
            target = step_cfg(&follow, steady_votes(white), COMP_BASE, COMP_GAIN, travel);
        }
        assert(follow.state != LINE_LOST);
        if (triggered && dwell_rem == 0 && (blind_rem > 0 || tick == blind_end_tick) &&
            blind_rem < 92)
        {
            if (follow.pred_active)
            {
                saw_pred_active = 1;
                if (follow.lost_ticks > max_pred_lost_tick)
                {
                    max_pred_lost_tick = follow.lost_ticks;
                }
                assert(follow.steer_q8 * direction > 0);
            }
        }
        if (blind_end_tick >= 0 && tick > blind_end_tick &&
            reacquired_tick < 0 && follow.state == LINE_TRACKING)
        {
            reacquired_tick = tick;
        }
        err = sensor_track_distance(&car, &track);
        if (err > max_err) max_err = err;
    }
    printf("Extended edge dwell (%d ms) + 460ms blind %s: max_pred=%d ms, reacq=%d ms, max_err=%.2f mm\n",
           pre_blind_stuck * LINE_PERIOD_MS,
           direction < 0 ? "Left " : "Right",
           max_pred_lost_tick * LINE_PERIOD_MS,
           (reacquired_tick >= 0 && blind_end_tick >= 0) ?
           (reacquired_tick - blind_end_tick) * LINE_PERIOD_MS : -1,
           max_err);
    assert(triggered);
    assert(pre_blind_stuck >= 20 && pre_blind_stuck < STUCK_EDGE_TICKS_EXP);
    assert(saw_pred_active);
    assert(max_pred_lost_tick * LINE_PERIOD_MS > 380);
    assert(reacquired_tick >= 0 && (reacquired_tick - blind_end_tick) * LINE_PERIOD_MS <= 300);
    assert(car.y * direction >= 320.0);
    assert(max_err < 32.0);
}

static void replay_curvature_ff_and_zero_crossing_safety(void)
{
    const uint64_t center = steady_votes(0xE7);
    const uint64_t far_right = steady_votes(0x7F);
    const uint64_t mid_right = steady_votes(0xDF);
    const uint64_t inner_left = steady_votes(0xF3);
    const uint64_t inner_right = steady_votes(0xCF);
    int dir_idx;

    /* 1. Curvature feedforward steers consistently in curve direction during blind arc. */
    for (dir_idx = 0; dir_idx < 2; ++dir_idx)
    {
        int direction = (dir_idx == 0) ? -1 : 1;
        Car car = {0};
        Track track;
        LineFollow follow;
        LineTargets target = {0, 0};
        double rem_l = 0.0;
        double rem_r = 0.0;
        int tick;
        int triggered = 0;
        int blind_rem = 0;
        int saw_pred = 0;

        track_init(&track, 0.0, 0.0, 0.0);
        track_add_line(&track, 240.0, 5.0);
        track_add_arc(&track, 175.0, direction * PI_VAL * 0.75, 5.0);
        track_add_line(&track, 250.0, 5.0);

        LineFollow_Reset(&follow);
        for (tick = 0; tick < 2000 && car.y * direction < 260.0; ++tick)
        {
            const double dt = LINE_PERIOD_MS / 1000.0;
            const double mpc = 0.17;
            int cnt_l;
            int cnt_r;
            int travel;
            uint8_t white;

            travel = advance(&car, target);
            rem_l += (car.left_mm_s * dt) / mpc;
            rem_r += (car.right_mm_s * dt) / mpc;
            cnt_l = (int)rem_l;
            rem_l -= cnt_l;
            cnt_r = (int)rem_r;
            rem_r -= cnt_r;
            LineFollow_FeedOdometry(&follow, cnt_l, cnt_r);

            white = read_probes_track(&car, &track);
            if (!triggered && car.x >= 310.0 && fabs(car.yaw) >= 0.40)
            {
                triggered = 1;
                blind_rem = 40; /* 200 ms blind arc */
            }
            if (blind_rem > 0)
            {
                white = LINE_ALL_WHITE;
                --blind_rem;
            }
            target = step_cfg(&follow, steady_votes(white), COMP_BASE, COMP_GAIN, travel);
            assert(follow.state != LINE_LOST);
            if (blind_rem > 0 && follow.pred_active)
            {
                saw_pred = 1;
                assert(follow.steer_q8 * direction > 0);
            }
        }
        assert(triggered && saw_pred);
        assert(car.y * direction >= 260.0);
    }

    /* 2. Zero-crossing protection on unloading / returning curve transition. */
    {
        LineFollow follow;
        int i;

        LineFollow_Reset(&follow);
        for (i = 0; i < 30; ++i)
        {
            LineFollow_FeedOdometry(&follow, 6, 4);
            step_cfg(&follow, far_right, COMP_BASE, COMP_GAIN, 5);
        }
        for (i = 0; i < 4; ++i)
        {
            LineFollow_FeedOdometry(&follow, 5, 5);
            step_cfg(&follow, mid_right, COMP_BASE, COMP_GAIN, 5);
        }
        assert(follow.steer_q8 > STEER_IN_STEP_Q8);
        for (i = 0; i < 25; ++i)
        {
            LineFollow_FeedOdometry(&follow, 4, 4);
            step_cfg(&follow, 0, COMP_BASE, COMP_GAIN, 4);
            assert(follow.state != LINE_LOST);
            assert(follow.steer_q8 >= -STEER_IN_STEP_Q8);
        }
    }

    /* 3. Zero-crossing / subtle near-straight dropout stays calm without spikes. */
    {
        LineFollow follow;
        int i;

        LineFollow_Reset(&follow);
        for (i = 0; i < 40; ++i)
        {
            uint64_t v = (i % 4 == 0) ? inner_right : ((i % 4 == 2) ? inner_left : center);
            LineFollow_FeedOdometry(&follow, 8, 8);
            step_cfg(&follow, v, COMP_BASE, COMP_GAIN, 8);
        }
        for (i = 0; i < 25; ++i)
        {
            LineFollow_FeedOdometry(&follow, 4, 4);
            step_cfg(&follow, 0, COMP_BASE, COMP_GAIN, 4);
            assert(follow.state != LINE_LOST);
            assert(abs(follow.steer_q8) <= COMP_BASE * LINE_SPEED_UNIT / 2);
        }
    }
    printf("Curvature feedforward & zero-crossing safety: verified\n");
}

static void replay_progressive_widening_sweep(void)
{
    const uint64_t far_left = steady_votes(0xFE);

    /* 1. Phase 2 progressive widening waveform (no abrupt 85% 640 ms slam). */
    {
        LineFollow follow;
        LineTargets target;
        int leg_ticks[12];
        int leg_peak_pct[12];
        int leg_count = 0;
        int prev_dir = -1;
        int cur_ticks = 0;
        int cur_peak = 0;
        int i;

        memset(leg_ticks, 0, sizeof(leg_ticks));
        memset(leg_peak_pct, 0, sizeof(leg_peak_pct));
        LineFollow_Reset(&follow);
        /* Short span (< 32 mm) so Phase 1 is skipped and Phase 2 executes directly. */
        for (i = 0; i < 20; ++i)
        {
            step_cfg(&follow, far_left, COMP_BASE, COMP_GAIN, 1);
        }

        for (i = 0; i < EDGE_LOST_TICKS_EXP - 1; ++i)
        {
            int ratio_pct;
            int dir;

            target = step_cfg(&follow, 0, COMP_BASE, COMP_GAIN, 1);
            assert(follow.state == LINE_SEARCHING);
            assert(follow.pred_active == 0);
            (void)target;
            ratio_pct = (follow.speed_q8 > 0) ?
                        (abs(follow.steer_q8) * 100 / follow.speed_q8) : 0;
            dir = (follow.steer_q8 > 0) ? 1 : ((follow.steer_q8 < 0) ? -1 : 0);

            if (dir != 0 && dir != prev_dir)
            {
                if (leg_count < 12)
                {
                    leg_ticks[leg_count] = cur_ticks;
                    leg_peak_pct[leg_count] = cur_peak;
                    ++leg_count;
                }
                prev_dir = dir;
                cur_ticks = 1;
                cur_peak = ratio_pct;
            }
            else
            {
                ++cur_ticks;
                if (ratio_pct > cur_peak) cur_peak = ratio_pct;
            }
        }
        if (leg_count < 12 && cur_ticks > 0)
        {
            leg_ticks[leg_count] = cur_ticks;
            leg_peak_pct[leg_count] = cur_peak;
            ++leg_count;
        }
        printf("Progressive sweep legs=%d: L1=(%dms,%d%%), L2=(%dms,%d%%), L3=(%dms,%d%%)\n",
               leg_count,
               leg_ticks[1] * LINE_PERIOD_MS, leg_peak_pct[1],
               leg_ticks[2] * LINE_PERIOD_MS, leg_peak_pct[2],
               leg_ticks[3] * LINE_PERIOD_MS, leg_peak_pct[3]);
        assert(leg_count >= 4);
        /* Leg 1 must NOT slam straight to 85% for 640 ms. */
        assert(leg_ticks[1] * LINE_PERIOD_MS < 560);
        assert(leg_peak_pct[1] < 78);
        /* Subsequent alternating legs widen smoothly without 640 ms slam. */
        for (i = 1; i < leg_count - 1; ++i)
        {
            assert(leg_ticks[i] * LINE_PERIOD_MS < 560);
        }
        assert(leg_peak_pct[leg_count - 2] > leg_peak_pct[1] ||
               leg_peak_pct[leg_count - 1] > leg_peak_pct[1]);
        assert(leg_ticks[2] >= leg_ticks[1] - 2);
    }

    /* 2. Closed-loop S-curve reversal blindout: Phase 1 -> Phase 2 progressive sweep reacquires. */
    {
        Car car = {0};
        Track track;
        LineFollow follow;
        LineTargets target = {0, 0};
        double rem_l = 0.0;
        double rem_r = 0.0;
        int tick;
        int triggered = 0;
        int blind_rem = 0;
        int blind_end_tick = -1;
        int saw_phase2 = 0;
        int reacquired_tick = -1;

        track_init(&track, 0.0, 0.0, 0.0);
        track_add_line(&track, 240.0, 5.0);
        track_add_arc(&track, 135.0, -PI_VAL, 5.0);
        track_add_arc(&track, 200.0, PI_VAL * 0.75, 5.0);
        track_add_line(&track, 300.0, 5.0);

        LineFollow_Reset(&follow);
        for (tick = 0; tick < 3600 && car.y > -550.0; ++tick)
        {
            const double dt = LINE_PERIOD_MS / 1000.0;
            const double mpc = 0.17;
            int cnt_l;
            int cnt_r;
            int travel;
            uint8_t white;

            travel = advance(&car, target);
            rem_l += (car.left_mm_s * dt) / mpc;
            rem_r += (car.right_mm_s * dt) / mpc;
            cnt_l = (int)rem_l;
            rem_l -= cnt_l;
            cnt_r = (int)rem_r;
            rem_r -= cnt_r;
            LineFollow_FeedOdometry(&follow, cnt_l, cnt_r);

            white = read_probes_track(&car, &track);
            if (!triggered && car.yaw <= -2.2)
            {
                triggered = 1;
                blind_rem = 170; /* 850 ms blindout across inflection: Phase 1 -> Phase 2 */
            }
            if (blind_rem > 0)
            {
                white = LINE_ALL_WHITE;
                --blind_rem;
                if (blind_rem == 0) blind_end_tick = tick;
            }
            target = step_cfg(&follow, steady_votes(white), COMP_BASE, COMP_GAIN, travel);
            assert(follow.state != LINE_LOST);
            if (blind_rem > 0 && follow.state == LINE_SEARCHING && !follow.pred_active)
            {
                saw_phase2 = 1;
            }
            if (blind_end_tick >= 0 && tick > blind_end_tick &&
                reacquired_tick < 0 && follow.state == LINE_TRACKING)
            {
                reacquired_tick = tick;
            }
        }
        assert(triggered && saw_phase2);
        assert(reacquired_tick >= 0 && (reacquired_tick - blind_end_tick) * LINE_PERIOD_MS <= 500);
        assert(car.y <= -550.0);
        printf("S-curve reversal blindout -> Phase 2 reacquired in %d ms\n",
               (reacquired_tick - blind_end_tick) * LINE_PERIOD_MS);
    }
}

static void replay_combined_budget_phase1_and_phase2(void)
{
    const uint64_t center = steady_votes(0xE7);
    const uint64_t inner_right = steady_votes(0xCF); /* X5+X6 (+57) */
    const uint64_t mid_right = steady_votes(0xDF);   /* X6 (+85 < 140) */
    const uint64_t outer_right = steady_votes(0xBF); /* X7 (+142 >= 140) */
    const uint64_t chatter = soft_votes_for_mask(0x40, 3);
    LineFollow follow;
    LineTargets target;
    int i;
    int saw_phase1;
    int saw_phase2;

    /* 1. Faster speed (base=12): hits 22 cm (1300 counts) across Phase 1 + Phase 2
          before speed-scaled timeout limit. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 35; ++i)
    {
        uint64_t v = (i < 15) ? center : ((i < 25) ? inner_right : outer_right);
        LineFollow_FeedOdometry(&follow, 12, 10);
        step_cfg(&follow, v, 12, COMP_GAIN, 11);
    }
    saw_phase1 = 0;
    saw_phase2 = 0;
    for (i = 0; i < 400; ++i)
    {
        uint64_t v = (i % 15 == 5) ? chatter : 0;
        int travel = (follow.speed_q8 + 128) / LINE_SPEED_UNIT;
        if (travel < 5) travel = 5;
        LineFollow_FeedOdometry(&follow, travel, travel);
        target = step_cfg(&follow, v, 12, COMP_GAIN, travel);
        if (follow.state == LINE_LOST) break;
        if (follow.pred_active) saw_phase1 = 1;
        else if (follow.state == LINE_SEARCHING) saw_phase2 = 1;
    }
    assert(saw_phase1 && saw_phase2);
    assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    assert(follow.lost_distance >= 1300);
    assert(follow.lost_ticks * LINE_PERIOD_MS < 1460);
    target = step_cfg(&follow, center, 12, COMP_GAIN, 0);
    assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    printf("Combined budget fast (B=12): Phase1+2 stopped by 22cm at dist=%d, t=%d ms\n",
           follow.lost_distance, follow.lost_ticks * LINE_PERIOD_MS);

    /* 2. Nominal speed (base=8, near-center last_position=+85, slow crawl):
          hits 2200 ms timeout before 1300 counts. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 60; ++i)
    {
        uint64_t v = (i < 20) ? center : ((i < 40) ? inner_right : mid_right);
        LineFollow_FeedOdometry(&follow, 7, 6);
        step_cfg(&follow, v, COMP_BASE, COMP_GAIN, 6);
    }
    assert(abs(follow.last_position) < 140);
    saw_phase1 = 0;
    saw_phase2 = 0;
    for (i = 0; i < CENTER_LOST_TICKS_EXP + 20; ++i)
    {
        uint64_t v = (i % 20 == 7) ? chatter : 0;
        LineFollow_FeedOdometry(&follow, 2, 2);
        target = step_cfg(&follow, v, COMP_BASE, COMP_GAIN, 2);
        if (follow.state == LINE_LOST) break;
        if (follow.pred_active) saw_phase1 = 1;
        else if (follow.state == LINE_SEARCHING) saw_phase2 = 1;
    }
    assert(saw_phase1 && saw_phase2);
    assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    assert(follow.lost_distance < 1300);
    assert(follow.lost_ticks == CENTER_LOST_TICKS_EXP);
    target = step_cfg(&follow, center, COMP_BASE, COMP_GAIN, 0);
    assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    printf("Combined budget nominal (B= 8): Phase1+2 stopped by timeout at dist=%d, t=%d ms\n",
           follow.lost_distance, follow.lost_ticks * LINE_PERIOD_MS);

    /* 3. Slower speed (base=5, slow crawl): hits speed-scaled timeout (> 2400 ms) before 1300 counts. */
    LineFollow_Reset(&follow);
    for (i = 0; i < 75; ++i)
    {
        uint64_t v = (i < 25) ? center : ((i < 50) ? inner_right : mid_right);
        LineFollow_FeedOdometry(&follow, 5, 4);
        step_cfg(&follow, v, 5, COMP_GAIN, 4);
    }
    assert(abs(follow.last_position) < 140);
    saw_phase1 = 0;
    saw_phase2 = 0;
    for (i = 0; i < 900; ++i)
    {
        uint64_t v = (i % 20 == 9) ? chatter : 0;
        LineFollow_FeedOdometry(&follow, 1, 1);
        target = step_cfg(&follow, v, 5, COMP_GAIN, 1);
        if (follow.state == LINE_LOST) break;
        if (follow.pred_active) saw_phase1 = 1;
        else if (follow.state == LINE_SEARCHING) saw_phase2 = 1;
    }
    assert(saw_phase1 && saw_phase2);
    assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    assert(follow.lost_distance < 1300);
    assert(follow.lost_ticks * LINE_PERIOD_MS >= 3200 &&
           follow.lost_ticks * LINE_PERIOD_MS <= 4000);
    target = step_cfg(&follow, center, 5, COMP_GAIN, 0);
    assert(follow.state == LINE_LOST && target.left_q8 == 0 && target.right_q8 == 0);
    printf("Combined budget slow (B= 5): Phase1+2 stopped by scaled timeout at dist=%d, t=%d ms\n",
           follow.lost_distance, follow.lost_ticks * LINE_PERIOD_MS);
}

static void replay_fractional_pid(void)
{
    SpeedPID a;
    SpeedPID b;
    SpeedPID_Init(&a, 24.0f, 5.0f, 7000);
    SpeedPID_Init(&b, 24.0f, 5.0f, 7000);
    a.target = 8.25f;
    b.target = 7.75f;
    assert(SpeedPID_Update(&a, 8) > SpeedPID_Update(&b, 8));
    a.target = 0;
    assert(SpeedPID_Update(&a, 8) == 0);
}

int main(void)
{
    RunMetrics base_left;
    RunMetrics base_right;
    RunMetrics comp_left;
    RunMetrics comp_right;

    setvbuf(stdout, NULL, _IONBF, 0);

    replay_votes_and_steering();
    replay_loss_limits();
    replay_split_and_edge_guard();
    replay_outer_cap_slew_invariant();

    /* Inter-probe gaps across 6 mm, 10 mm, and 16 mm line widths (8-probe 10 mm pitch). */
    replay_inter_probe_gap(-10.0, 0, 6.0, BASE, GAIN, 350);
    replay_inter_probe_gap( 10.0, 0, 6.0, BASE, GAIN, 350);
    replay_inter_probe_gap(-10.0, 1, 6.0, BASE, GAIN, 350);
    replay_inter_probe_gap( 10.0, 1, 6.0, BASE, GAIN, 350);
    replay_inter_probe_gap(-20.0, 0, 6.0, BASE, GAIN, 550);
    replay_inter_probe_gap( 20.0, 0, 6.0, BASE, GAIN, 550);
    replay_inter_probe_gap(-20.0, 1, 6.0, BASE, GAIN, 350);
    replay_inter_probe_gap( 20.0, 1, 6.0, BASE, GAIN, 350);

    replay_inter_probe_gap(-10.0, 0, 10.0, COMP_BASE, COMP_GAIN, 400);
    replay_inter_probe_gap( 10.0, 0, 10.0, COMP_BASE, COMP_GAIN, 400);
    replay_inter_probe_gap(-10.0, 1, 10.0, COMP_BASE, COMP_GAIN, 400);
    replay_inter_probe_gap( 10.0, 1, 10.0, COMP_BASE, COMP_GAIN, 400);
    replay_inter_probe_gap(-20.0, 0, 10.0, COMP_BASE, COMP_GAIN, 600);
    replay_inter_probe_gap( 20.0, 0, 10.0, COMP_BASE, COMP_GAIN, 600);
    replay_inter_probe_gap(-20.0, 1, 10.0, COMP_BASE, COMP_GAIN, 400);
    replay_inter_probe_gap( 20.0, 1, 10.0, COMP_BASE, COMP_GAIN, 400);

    replay_inter_probe_gap(-10.0, 0, 16.0, COMP_BASE, COMP_GAIN, 400);
    replay_inter_probe_gap( 10.0, 1, 16.0, COMP_BASE, COMP_GAIN, 400);
    replay_inter_probe_gap(-20.0, 0, 16.0, COMP_BASE, COMP_GAIN, 600);
    replay_inter_probe_gap( 20.0, 1, 16.0, COMP_BASE, COMP_GAIN, 400);

    replay_curved_inter_probe_gap(-1, 6.0, 10.0, COMP_BASE, COMP_GAIN);
    replay_curved_inter_probe_gap( 1, 6.0, -10.0, COMP_BASE, COMP_GAIN);
    replay_curved_inter_probe_gap(-1, 6.0, 20.0, COMP_BASE, COMP_GAIN);
    replay_curved_inter_probe_gap( 1, 6.0, -20.0, COMP_BASE, COMP_GAIN);

    /* Edge probe & red-border noise immunity (X1=0xFE, X8=0x7F). */
    replay_edge_noise_immunity(0xFE, BASE, GAIN);
    replay_edge_noise_immunity(0x7F, BASE, GAIN);
    replay_edge_noise_immunity(0xFE, COMP_BASE, COMP_GAIN);
    replay_edge_noise_immunity(0x7F, COMP_BASE, COMP_GAIN);

    /* 250 mm bends: verify smooth zero-oscillation cornering at both speeds. */
    base_left = replay_bend_cfg(-1, BASE, GAIN);
    base_right = replay_bend_cfg(1, BASE, GAIN);
    comp_left = replay_bend_cfg(-1, COMP_BASE, COMP_GAIN);
    comp_right = replay_bend_cfg(1, COMP_BASE, COMP_GAIN);
    assert(base_left.steer_reversals == 0 && base_right.steer_reversals == 0);
    assert(comp_left.steer_reversals == 0 && comp_right.steer_reversals == 0);

    /* Straight-line anti-oscillation under realistic motor lag, delay & bias. */
    replay_straight_and_lag_stability(COMP_BASE, COMP_GAIN);

    /* Small-radius 180 deg hairpin U-turns. */
    replay_hairpin_180(150.0, -1, COMP_BASE, COMP_GAIN);
    replay_hairpin_180(150.0,  1, COMP_BASE, COMP_GAIN);
    replay_hairpin_180(120.0, -1, COMP_BASE, COMP_GAIN);
    replay_hairpin_180(120.0,  1, COMP_BASE, COMP_GAIN);
    replay_hairpin_180(120.0, -1, BASE, GAIN);

    /* Continuous reverse S-bends (R = 200 mm left -> right -> left). */
    replay_reverse_s_bends(BASE, GAIN);
    replay_reverse_s_bends(COMP_BASE, COMP_GAIN);

    /* T-junction & Y-branch fork. */
    replay_t_junction_and_y_fork(COMP_BASE, COMP_GAIN);
    replay_y_fork_main_perturbed(COMP_BASE, COMP_GAIN);

    /* Genuine off-track LINE_LOST latch. */
    replay_genuine_off_track_closed_loop(COMP_BASE, COMP_GAIN);

    /* Sluggish/intermittent sensor & blind-dropout next-refresh response tests. */
    replay_sluggish_intermittent_sensor();
    replay_blind_dropout_in_turn(-1);
    replay_blind_dropout_in_turn(1);
    replay_blind_dropout_on_return();

    /* Exact PDF hairpin->S-bend, Case D reverse sweep, stuck-edge failsafe,
       and 250ms blind-curve quadratic-arc trajectory prediction. */
    replay_pdf_hairpin_to_right_sbend(120.0, 220.0);
    replay_pdf_hairpin_to_right_sbend(100.0, 220.0);
    replay_edge_loss_sbend_reverse_sweep();
    replay_stuck_edge_sensor_failsafe();
    replay_blind_curve_trajectory_prediction(-1);
    replay_blind_curve_trajectory_prediction(1);

    /* New R2 regression tests: extended edge-dwell + >380ms Phase 1 prediction,
       curvature feedforward & zero-crossing safety, progressive widening sweep,
       and combined 22cm / speed-scaled timeout stop across Phase 1 + Phase 2. */
    replay_extended_edge_dwell_and_prediction(-1);
    replay_extended_edge_dwell_and_prediction(1);
    replay_curvature_ff_and_zero_crossing_safety();
    replay_progressive_widening_sweep();
    replay_combined_budget_phase1_and_phase2();

    replay_fractional_pid();
    puts("Line-follow replay passed.");
    return 0;
}
