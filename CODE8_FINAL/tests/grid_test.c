/* Host test: gcc -std=c99 -Wall -Wextra -Werror tests/grid_test.c
 * App/follow_core.c App/final_course.c App/sensor_math.c -o Objects/grid_test.exe
 * Ideal sensor/encoder/IMU input. Check the actual table and state transitions,
 * not tyre slip, brake calibration or the real dimensions of a particular track.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../App/follow_core.h"

static const char *const names[] = {"PLAN1(468)", "PLAN2(248)", "PLAN3(138)", "PLAN4(349)"};
/* Reference paths in the left lane. R/r = +/-r, C/c = +/-c. */
static const char *const paths[] = {
    "CCRcrCRRCrcRRcrCCR", "CRCrcRRcrCCCRcrCRR",
    "CRcrCRRRcrCCCrcRRC", "RCCrcRRRcrCCCRcrCR"
};

static void check_grid(unsigned plan, int mirror, int jump, int test_mm)
{
    follow_t car;
    follow_input_t in = {0};
    int edges = 0, turns = 0, advances = 0, final_yaw = 0, early_exit = 0;
    int r = 0, c = 0;
    const int sign = mirror ? -1 : 1;
    follow_init(&car, 0);
    car.grid_plan = (uint8_t)plan;
    car.mirror = (uint8_t)mirror;
    car.shortcut_en = (uint8_t)jump;
    in.gyro_ok = 1;
    in.right_channel = in.calibrated = 8;
    if (test_mm) {
        in.mask = 0x18;
        assert(follow_grid_start(&car, &in, (uint16_t)test_mm));
        assert(!strcmp(follow_step_name(&car), "GRID_APPROACH"));
        for (int j = 1; j <= 75; ++j) {
            in.now += 10;
            in.dist_mm += 4;
            in.mask = j >= 74 ? 0x42 : 0x18;
            follow_step(&car, &in);
        }
        assert(!strcmp(follow_step_name(&car), "GRID_ENTRY_ALIGN"));
        assert(in.dist_mm == 300 && car.state == FC_PUSH);
    } else {
        assert(follow_start(&car, &in));
        while (car.step_idx < car.total_steps && strcmp(follow_step_name(&car), "TO_GRID_ENTRY"))
            ++car.step_idx;
        assert(car.step_idx < car.total_steps);
        car.state = FC_LINE;
        /* The long lead-in takes more than the isolated run's 3.5 seconds. */
        for (int j = 1; j <= 375; ++j) {
            in.now += 10;
            in.dist_mm += 4;
            in.mask = j >= 374 ? 0x42 : 0x18;
            follow_step(&car, &in);
        }
        assert(!strcmp(follow_step_name(&car), "GRID_ENTRY_ALIGN"));
    }
    assert(!car.arc_en && !strcmp(final_grid_plan_name(car.grid_plan), names[plan]));
    assert(car.step_idx < car.total_steps && car.state == FC_PUSH);
    in.dist_mm += 80;
    in.now += 10;
    follow_step(&car, &in);
    const int align = test_mm ? test_mm : GRID_CROSS_PUSH_MM;
    int crossing = 0, push = 0, line_mm = 0;
    int brake_ticks = 0;
    for (int frame = 0; frame < 6000; ++frame) {
        if (car.state == FC_STOP) break;
        if (!strcmp(follow_step_name(&car), "POST_U_30")) break;
        in.now += CONTROL_PERIOD_MS;
        in.mask = 0;
        in.gz_dps10 = 0;
        int32_t moved = in.dist_mm - car.step_start_mm;
        switch (car.state) {
        case FC_LINE:
            if (!strcmp(follow_step_name(&car), "GRID_EXIT")) {
                assert(test_mm && edges == 18 && moved < 100);
                in.mask = 0x18;
                in.dist_mm += 4;
                break;
            }
            if (in.now - car.entered == CONTROL_PERIOD_MS) {
                int angle = ((-in.yaw10 * sign) % 3600 + 3600) % 3600;
                assert(angle % 900 == 450 && edges < 18);
                char dir = "CrcR"[angle / 900];
                assert(paths[plan][edges] == dir);
                r += (dir == 'R') - (dir == 'r');
                c += (dir == 'C') - (dir == 'c');
                /* Inject observed post-turn distances. Only a straight crossing
                 * measures a full pitch from the previous sensor event. */
                const int pitch = mirror ? 335 : 325;
                line_mm = !edges ? pitch-125 : (dir == paths[plan][edges-1] ? pitch-45 : pitch-195);
                push = dir == paths[plan][edges+1] ? 45 : align;
                ++edges;
                if (edges < 18 && r == 3 && c == 3) ++early_exit;
            }
            in.dist_mm += 5;
            in.mask = moved >= line_mm - 10 ? 0xff : 0x18;
            assert(moved < line_mm);
            break;
        case FC_PUSH:
            assert(moved < push);
            if (!moved) {
                ++advances;
                if (push == 45) ++crossing;
            }
            in.dist_mm += 5;
            in.mask = 0x18;
            break;
        case FC_CORNER_WAIT:
            final_yaw = in.yaw10 - sign * car.turn_dir * car.turn_target10;
            break;
        case FC_PIVOT:
            assert(!car.turn_arc && car.turn_gyro);
            in.gz_dps10 = (int16_t)(-sign * car.turn_dir * 2000);
            in.yaw10 += in.gz_dps10 / 100;
            break;
        case FC_SETTLE:
            in.yaw10 = final_yaw;
            in.mask = 0x18;
            break;
        case FC_FINISH_OVER:
            assert(test_mm && car.left == MOTOR_BRAKE_PWM && car.right == MOTOR_BRAKE_PWM);
            ++brake_ticks;
            break;
        default:
            assert(0);
        }
        fc_state_t before = car.state;
        follow_step(&car, &in);
        if (before == FC_LINE && car.state == FC_PUSH) assert(moved + 5 == line_mm);
        if (before == FC_PUSH && car.state != FC_PUSH) {
            assert(moved + 5 == push);
            assert(car.state == (push == 45 ? FC_LINE : FC_CORNER_WAIT));
        }
        if (before == FC_CORNER_WAIT && car.state == FC_PIVOT) ++turns;
    }
    if (test_mm) {
        assert(car.state == FC_STOP && car.why == WHY_GRID_DONE);
        assert(!strcmp(follow_reason_name(car.why), "grid_done"));
        assert(car.step_idx == car.total_steps && car.total_steps == grid_test_total(plan));
        assert(!car.left && !car.right && brake_ticks == TURN_BRAKE_MS / CONTROL_PERIOD_MS);
    } else {
        assert(!strcmp(follow_step_name(&car), "POST_U_30"));
        assert(car.state == FC_LINE && car.why == WHY_NONE);
    }
    assert(edges == 18 && advances == 18 && r == 3 && c == 3);
    assert(crossing == (plan < 2 ? 4 : 5));
    assert(in.yaw10 % 3600 == 0);
    assert(turns == (plan < 2 ? 15 : 14) && car.turns == turns);
    assert(early_exit == (plan == 3));
    if (test_mm) {
        assert(follow_start(&car, &in));
        assert(!car.grid_test_mm && !strcmp(follow_step_name(&car), "START_EXIT_BOX"));
    }
}

/* Begin on S02 of 468, directly after crossing S01. Recreate the relative
 * encoder and mask data without assuming that the bot has actually turned. */
static void line_tick(follow_t *car, follow_input_t *in, int mm, uint8_t mask)
{
    in->dist_mm = mm;
    in->mask = mask;
    in->now += CONTROL_PERIOD_MS;
    follow_step(car, in);
}

static void check_crossing(int isolated)
{
    follow_t car;
    follow_input_t in = {0};
    in.gyro_ok = 1;
    in.calibrated = in.right_channel = 8;
    in.mask = 0x18;
    follow_init(&car, 0);
    if (isolated) assert(follow_grid_start(&car, &in, 115));
    else assert(follow_start(&car, &in));
    while (car.step_idx < car.total_steps && strcmp(follow_step_name(&car), "G1_S01_C"))
        ++car.step_idx;
    assert(car.step_idx < car.total_steps);
    car.state = FC_PUSH;
    line_tick(&car, &in, 45, 0xff);
    assert(car.state == FC_LINE && !car.grid_armed);
    const follow_t start = car;
    const follow_input_t first = in;
    /* A stale wide mask cannot arm a new edge, even past 90 mm. */
    line_tick(&car, &in, 135, 0xff);
    line_tick(&car, &in, 139, 0xff);
    assert(!car.grid_armed && car.state == FC_LINE);
    line_tick(&car, &in, 145, 0x18);
    line_tick(&car, &in, 149, 0x18);
    assert(car.grid_armed);
    for (int i = 0; i < 28; ++i) line_tick(&car, &in, 153 + 4*i, 0);
    assert(car.state == FC_LINE && car.grid_armed);
    line_tick(&car, &in, 290, 0xff);
    line_tick(&car, &in, 295, 0x18);
    line_tick(&car, &in, 320, 0x1f);
    assert(car.state == FC_LINE);
    line_tick(&car, &in, 325, 0x1f);
    assert(car.state == FC_PUSH && !strcmp(follow_step_name(&car), "G1_S02_C"));
    /* A late second hit, no progress and sustained blue must all stop the car. */
    car = start; in = first;
    line_tick(&car, &in, 55, 0x18);
    line_tick(&car, &in, 60, 0x18);
    line_tick(&car, &in, 45 + 344, 0xff);
    line_tick(&car, &in, 45 + 347, 0xff);
    assert(car.state == FC_PUSH);
    car = start; in = first;
    line_tick(&car, &in, 55, 0x18);
    line_tick(&car, &in, 60, 0x18);
    line_tick(&car, &in, 45 + 409, 0xff);
    line_tick(&car, &in, 45 + 410, 0xff);
    assert(car.state == FC_PUSH);
    car = start; in = first;
    line_tick(&car, &in, 55, 0x18);
    line_tick(&car, &in, 60, 0x18);
    line_tick(&car, &in, 45 + 409, 0xff);
    line_tick(&car, &in, 45 + 411, 0xff);
    assert(car.state == FC_STOP && car.why == WHY_STEP_TIMEOUT && car.step_idx == start.step_idx);
    car = start; in = first;
    for (int i = 0; i < 350; ++i) line_tick(&car, &in, 100, 0x18);
    assert(car.state == FC_STOP && car.why == WHY_STEP_TIMEOUT);
    car = start; in = first;
    for (int i = 0; i < 65; ++i) line_tick(&car, &in, 160, 0);
    assert(car.state == FC_STOP && car.why == WHY_NO_LINE);
    car = start; in = first;
    line_tick(&car, &in, 55, 0x18);
    line_tick(&car, &in, 60, 0x18);
    line_tick(&car, &in, 45 + 85, 0xff);
    line_tick(&car, &in, 45 + 89, 0xff);
    assert(car.state == FC_LINE && !car.evt_hits);
    line_tick(&car, &in, 45 + 100, 0x18);
    line_tick(&car, &in, 45 + 118, 0xf0);
    line_tick(&car, &in, 45 + 122, 0xf0);
    assert(car.state == FC_PUSH);
}

static void check_grid_guards(void)
{
    follow_t car;
    follow_input_t in = {0};
    assert(grid_ticket_plan("138") == 2 && grid_ticket_plan("111") < 0);
    assert(grid_request_mm("X1380120", 2, 0) == 120);
    assert(grid_request_mm("X1381090", 2, 1) == 90);
    assert(!grid_request_mm("X1380120", 2, 1));
    assert(!grid_request_mm("X1381120", 3, 1));
    assert(!grid_request_mm("X1381141", 2, 1));
    assert(!grid_request_mm("X13811", 2, 1));
    follow_init(&car, 0);
    in.calibrated = in.right_channel = 8;
    in.gyro_ok = 1;
    assert(!follow_grid_start(&car, &in, 120));
    in.mask = 0xff;
    assert(!follow_grid_start(&car, &in, 120));
    in.mask = 0x18;
    assert(!follow_grid_start(&car, &in, 89));
    assert(follow_grid_start(&car, &in, 120));
    for (int j = 0; j < 150; ++j) {
        in.now += 10;
        in.dist_mm += 4;
        follow_step(&car, &in);
    }
    assert(car.state == FC_STOP && car.why == WHY_GRID_ENTRY && !car.left && !car.right);
    assert(follow_grid_start(&car, &in, 120));
    in.gyro_ok = 0;
    in.now += 10;
    follow_step(&car, &in);
    assert(car.state == FC_STOP && car.why == WHY_GRID_IMU);
}

int main(void)
{
    assert(GRID_PITCH_MM == 325 && GRID_LINE_WIDTH_MM == 20);
    assert(GRID_STEP_MIN_MM == 90 && GRID_STEP_MAX_MM == 410);
    assert(GRID_CROSS_PUSH_MM == 100 && GRID_PASS_PUSH_MM == 45);
    check_crossing(0);
    check_crossing(1);
    check_grid_guards();
    for (unsigned i = 0; i < FINAL_GRID_PLANS; ++i)
        for (int b = 0; b <= 1; ++b) {
            for (int j = 0; j <= 1; ++j)
                check_grid(i, b, j, 0);
            for (int mm = 90; mm <= 140; mm += 5)
                check_grid(i, b, 1, mm);
        }
    puts("PASS 16 full-route grid cases, 88 isolated runs, 349 exit revisit and guards");
    return 0;
}
