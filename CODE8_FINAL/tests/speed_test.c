/* Host only. Drive the actual dispatcher at its normal 10 ms control period. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../App/follow_core.h"
#include "../App/sensor_math.h"

static follow_t c;
static follow_input_t in;

static const final_step_t *begin(int lane, unsigned plan, int speed, const char *name)
{
    memset(&in, 0, sizeof in);
    in.calibrated = in.right_channel = 8;
    in.gyro_ok = 1;
    follow_init(&c, 0);
    assert(c.fast_mode == FAST_OFF && !c.fast_extra);
    c.mirror = (uint8_t)lane;
    c.grid_plan = (uint8_t)plan;
    c.fast_mode = (uint8_t)speed;
    assert(follow_start(&c, &in));
    for (c.step_idx = 0; c.step_idx < c.total_steps; ++c.step_idx)
        if (!strcmp(follow_step_name(&c), name)) break;
    assert(c.step_idx < c.total_steps);
    c.state = FC_LINE;
    c.reacquiring = 0;
    c.step_start_mm = 1567; /* Test a step-local, nonzero odometer origin. */
    return final_course_get(1, plan, c.step_idx, lane);
}

static void tick(int mm, int mask, int gz)
{
    in.now += CONTROL_PERIOD_MS;
    in.dist_mm = c.step_start_mm + mm;
    in.mask = (uint8_t)mask;
    in.position = sensor_math_mask_position(in.mask);
    in.gz_dps10 = (int16_t)gz;
    follow_step(&c, &in);
}

static void check_window(int lane, unsigned plan, unsigned mode, const char *name, int peak)
{
    const final_step_t *s = begin(lane, plan, mode, name);
    int sprint = s->act == FA_SPRINT_FINISH;
    int first = sprint ? 350 : 180;
    int end = sprint ? 6300 : (int)s->min_mm - 300;
    int last = sprint ? 6799 : (int)s->min_mm - 1;
    int base = sprint ? 560 : 370;
    int enabled = sprint ? mode >= FAST_END : mode == FAST_FULL && (s->flags & FF_FAST_MID);
    int max = 0, prev = 0;
    assert(end > first + 200);
    for (int d = 0; d < last; d += 5) {
        tick(d, 0x18, 0);
        assert(c.state == FC_LINE && c.left == c.right);
        assert(c.fast_extra >= 0 && c.fast_extra <= prev + FAST_RISE_PER_TICK);
        assert(c.left <= LINE_MAX_PWM && c.left <= peak);
        if (d < first || d >= end || !enabled) assert(!c.fast_extra);
        if (d >= end) assert(c.left == base);
        if (d >= end - 100) assert(c.fast_extra <= prev);
        if (c.left > max) max = c.left;
        prev = c.fast_extra;
    }
    assert(max == (enabled ? peak : base));
    if (sprint) {
        tick(6800, 0x18, 0);
        assert(c.state == FC_FINISH_OVER && !c.fast_extra);
    } else {
        tick(s->min_mm, 0xff, 0);
        tick(s->min_mm + 4, 0xff, 0);
        assert(c.state == FC_PUSH && !c.fast_extra && !c.fast_hits);
    }
}

static void guards(int lane)
{
    const int bad_mask[] = {0, 0xff, 0x1b, 0x3c, 0x04, 0x18};
    for (unsigned bad = 0; bad < sizeof bad_mask/sizeof bad_mask[0]; ++bad) {
        begin(lane, 3, FAST_FULL, "TO_GRID_ENTRY");
        for (int i = 0; i < 35; ++i) tick(200+4*i, 0x18, 0);
        assert(c.fast_extra == FAST_GRID_IN_PWM - APPROACH_PWM);
        tick(340, bad_mask[bad], bad == 5 ? 221 : 0);
        assert(c.state == FC_LINE && !c.fast_extra && !c.fast_hits);
        for (int i = 0; i < (int)FAST_STABLE_TICKS-1; ++i) {
            tick(344+4*i, 0x18, 0);
            assert(!c.fast_extra);
        }
        for (int i = 0; i < 20; ++i) tick(400+4*i, 0x18, 0);
        assert(c.fast_extra > 0);
    }
    for (int k = 0; k < 4; ++k) {
        begin(lane, 0, FAST_END, "FINAL_SPRINT");
        if (k == 0) in.gyro_ok = 0;
        if (k == 1) c.arc_en = 1;
        if (k == 2) c.sprint_pwm = 580;
        if (k == 3) c.fast_mode = 3;
        for (int j = 0; j < 50; ++j) tick(400+6*j, 0x18, 0);
        assert(!c.fast_extra && c.left == c.sprint_pwm);
    }
    begin(lane, 0, FAST_FULL, "FINAL_SPRINT");
    c.reacquiring = 1;
    for (int i = 0; i < 16; ++i) {
        tick(4*i, 0, 0);
        assert(!c.fast_extra && !c.fast_hits);
    }
    for (int i = 0; i < 85; ++i) tick(65+6*i, 0x18, 0);
    assert(c.fast_extra == FAST_SPRINT_PWM-SPRINT_PWM);
    tick(580, 0, 0);
    assert(!c.fast_extra && c.state == FC_LINE);
    for (int i = 0; i < 26; ++i) tick(586+6*i, 0, 0);
    assert(c.state == FC_STOP && c.why == WHY_NO_LINE);
    begin(lane, 0, FAST_FULL, "FINAL_SPRINT");
    for (int i = 0; i < 35; ++i) tick(4500+6*i, 0x18, 0);
    tick(4720, 0xff, 0);
    assert(!c.fast_extra && c.state == FC_LINE);
    tick(4726, 0xff, 0);
    assert(c.state == FC_FINISH_OVER && !c.fast_extra);
}

int main(void)
{
    for (int lane = 0; lane < 2; ++lane) {
        guards(lane);
        for (unsigned plan = 0; plan < 4; ++plan) {
            for (int jump = 0; jump < 2; ++jump) {
                int flagged = 0;
                for (int j = 0; j < final_course_total(jump, plan); ++j) {
                    const final_step_t *s = final_course_get(jump, plan, j, lane);
                    if (!(s->flags & FF_FAST_MID)) continue;
                    ++flagged;
                    assert(!strcmp(s->name,"TO_GRID_ENTRY"));
                    assert(s->act == FA_LINE_EVT && (s->flags & FF_SLOW));
                }
                assert(flagged == 1);
            }
            for (int j = 0; j < grid_test_total(plan); ++j)
                assert(!(grid_test_get(plan, j)->flags & FF_FAST_MID));
            for (int mode = 0; mode <= 2; ++mode) {
                check_window(lane, plan, mode, "TO_GRID_ENTRY", 510);
                check_window(lane, plan, mode, "POST_UP_140", 370);
                check_window(lane, plan, mode, "FINAL_SPRINT", 620);
            }
        }
    }
    puts("PASS 72 speed windows, A/B whitelist, dropout, anti-dash, slew, approach and finish");
    return 0;
}
