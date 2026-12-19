/* Host only. Link with App/follow_core.c, App/sensor_math.c and App/final_course.c */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../App/follow_core.h"
#include "../App/sensor_math.h"

static follow_t car;
static follow_input_t in;

/* Test virtual A steering. The physical mirroring happens in main.c output(). */
static void tick(int mm, int mask, int yaw)
{
    in.now += CONTROL_PERIOD_MS;
    in.dist_mm = mm;
    in.mask = (uint8_t)mask;
    in.position = sensor_math_mask_position(in.mask);
    in.yaw10 = car.mirror ? -yaw : yaw;
    follow_step(&car, &in);
}

static void begin(int b, const char *name)
{
    memset(&in, 0, sizeof in);
    in.gyro_ok = 1;
    in.calibrated = in.right_channel = 8;
    follow_init(&car, 0);
    car.mirror = (uint8_t)b;
    assert(follow_start(&car, &in));
    for (car.step_idx = 0; car.step_idx < car.total_steps; car.step_idx++)
        if (!strcmp(follow_step_name(&car), name)) break;
    assert(car.step_idx < car.total_steps);
    car.state = FC_LINE;
}

static void corners(int b)
{
    int min = b ? 200 : 140;
    begin(b, "HEX_DN_R1");
    tick(min-8, 0xff, 0);
    tick(min-4, 0xff, 0);
    tick(min, 0xff, 0);
    assert(car.state == FC_LINE);
    tick(min+4, 0x18, 0);
    for (int i=0; i<3; ++i) tick(min+8+4*i, 0xe0, 0);
    assert(car.state == FC_LINE);
    tick(245, 0xf0, 0);
    tick(249, 0xf0, 0);
    assert(car.state == FC_PUSH && !car.hex_cut_mm);
    tick(350, 0, 0);
    assert(car.state == FC_PUSH);
    tick(351, 0, 0);
    assert(car.state == FC_CORNER_WAIT && car.turn_target10 == (b ? 810 : 780));

    begin(b, "HEX_DN_R1");
    tick(246, 0x18, 0);
    for (int i=1; i<=5; i++) tick(246+4*i, 0, 0);
    assert(car.state == FC_LINE);
    tick(270, 0, 0);
    assert(car.state == FC_PUSH && car.hex_cut_mm == 24);
    tick(347, 0, 0);
    assert(car.state == FC_PUSH);
    tick(348, 0, 0);
    assert(car.state == FC_CORNER_WAIT && !car.hex_cut_mm);

    begin(b, "HEX_UP_R1");
    tick(300, 0x18, 0);
    for (int i=1; i<=6; i++) tick(300+6*i, 0, 0);
    assert(car.state == FC_PUSH && car.hex_cut_mm == 32);

    begin(b, "HEX_DN_R2");
    tick(80, 0x18, 0);
    for (int i=1; i<=6; i++) tick(80+4*i, 0, 0);
    assert(car.state == FC_STOP && car.why == WHY_NO_LINE);

    begin(b, "HEX_DN_R2");
    tick(284, 0x0e, 0);
    tick(291, 0x0f, 0);
    tick(297, 0x0f, 0);
    assert(car.state == FC_PUSH && !strcmp(follow_step_name(&car), "HEX_EXIT_IN_ALIGN"));
}

static void crossing(int b)
{
    begin(b, "HEX_UP_R2");
    for (int mm=100;mm<270;mm+=5) tick(mm, 0x18, 0);
    tick(270, 0x21, 0);
    tick(274, 0x20, 0);
    tick(282, 0xf0, 0);
    tick(288, 0x70, 0);
    assert(car.state == FC_LINE);
    tick(295, 0x3c, 0);
    tick(301, 0x2e, 0);
    assert(car.state == FC_PUSH && !strcmp(follow_step_name(&car), "HEX_X_ALIGN"));
    assert(!car.hex_cut_mm);
    tick(402, 0, 0);
    assert(car.state == FC_PUSH);
    tick(403, 0, 0);
    assert(car.state == FC_CORNER_WAIT && car.turn_target10 == (b ? 1190 : 1120));
    assert(car.turn_dir == -1);

    begin(b, "HEX_UP_R2");
    tick(452, 0x18, 0);
    tick(456, 0x18, 0);
    tick(460, 0xff, 0);
    assert(car.state == FC_STOP && car.why == WHY_STEP_TIMEOUT);
    begin(b, "HEX_UP_R2");
    tick(260, 0x18, 0);
    for (int i=1; i<=20; i++) tick(260+i*4, 0, 0);
    assert(car.state == FC_STOP && car.why == WHY_NO_LINE);
}

/* Replay the top reference and turn launch using virtual yaw, not a fixed world heading. */
static void exit_angle(int b, int rotation, int incoming, int expected)
{
    begin(b, "HEX_TOP_ALIGN");
    car.state = FC_PUSH;
    tick(102, 0, 6300+rotation);
    assert(car.hex_top_valid && car.hex_top_yaw10 == 6300+rotation);
    while (strcmp(follow_step_name(&car), "HEX_EXIT_IN_ALIGN")) {
        ++car.step_idx;
        assert(car.step_idx < car.total_steps);
    }
    car.state = FC_PUSH;
    tick(204, 0, incoming+rotation);
    for (unsigned i=0; i<CORNER_PAUSE_MS; i+=10) tick(236, 0, incoming+rotation);
    assert(car.state==FC_PIVOT && car.turn_target10==expected && car.turn_dir==-1);
}

static void sprint(int b, int short_exit)
{
    begin(b, "HEX_EXIT_DROP_13");
    car.state = FC_PUSH;
    car.line_yaw = 5400;
    tick(100, 0, 5400);
    for (unsigned i=0; i<CORNER_PAUSE_MS; i+=10) tick(130, 0, 5400);
    assert(car.state==FC_PIVOT);
    tick(130, short_exit ? 0x18 : 0, 4780);
    tick(130, short_exit ? 0x18 : 0, 4760);
    assert(car.sprint_short == short_exit && car.state == FC_PIVOT);
    tick(130, 0, 4500);
    for (unsigned i=0; i<SETTLE_WAIT_MS; i+=10) tick(130, 0, 4500);
    assert(car.state == FC_LINE && car.reacquiring);
    for (int mm=0; mm<=150; mm+=3) {
        tick(130+mm, 0, 4500);
        if (mm<60) assert(car.left==car.right);
    }
    assert(car.state == FC_LINE && car.reacquiring);
    assert((short_exit ? car.left < car.right : car.left > car.right) &&
           car.left < FOLLOW_PWM && car.right < FOLLOW_PWM);
    tick(284, 0xff, 4500);
    tick(287, 0xff, 4500);
    assert(car.reacquiring);
    tick(290, 0x18, 4500);
    assert(car.reacquiring);
    tick(293, 0x18, 4500);
    assert(!car.reacquiring && car.state == FC_LINE);
    for (int i=0; i<25; i++) tick(300+i*4, 0, 4500);
    assert(car.state == FC_STOP && car.why == WHY_NO_LINE);

    begin(b, "FINAL_SPRINT");
    car.reacquiring = 1;
    tick(339, 0, 0);
    assert(car.state == FC_LINE);
    tick(340, 0, 0);
    assert(car.state==FC_STOP && car.why==WHY_NO_LINE && !car.left && !car.right);
    begin(b, "FINAL_SPRINT");
    car.reacquiring = 1;
    for (int i=0; i<160; ++i) tick(100, 0, 0);
    assert(car.state==FC_STOP && car.why==WHY_NO_LINE);
    begin(b, "FINAL_SPRINT");
    car.reacquiring = 1;
    tick(90, 0, -251);
    assert(car.state==FC_STOP && car.why==WHY_TURN_ANGLE);
    begin(b, "FINAL_SPRINT");
    car.reacquiring = 1;
    in.gyro_ok = 0;
    tick(90, 0, 0);
    assert(car.state==FC_STOP);
}

int main(void)
{
    for (int b=0; b<2; b++) {
        corners(b);
        crossing(b);
        exit_angle(b, -7180, 5160, 240);
        exit_angle(b, 113, 5090, 310);
        exit_angle(b, 0, 4800, 310);
        exit_angle(b, 0, 5350, 170);
        sprint(b, 0);
        sprint(b, 1);
    }
    puts("PASS A/B hex windows, X, coast, reference yaw, sprint directions, bounds and loss");
    return 0;
}
