/* Host only. Feed physical sensor/gyro samples through the real course dispatcher.
 * gcc -std=c99 -Wall -Wextra -Werror tests/opening_test.c App/follow_core.c
 *     App/final_course.c App/sensor_math.c -o Objects/opening_test.exe
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../App/follow_core.h"
#include "../App/sensor_math.h"

static follow_t c;
static follow_input_t in;
static const int yaw0 = 136, mm0 = 73;

static void check(const char *step)
{
    assert(c.state != FC_STOP && !strcmp(follow_step_name(&c), step));
}

/* Right in A coordinates is physical left on B. Test nonzero initial readings. */
static void sample(int mm, int yaw, int rate, uint8_t mask)
{
    int sign = c.mirror ? 1 : -1;
    in.now += CONTROL_PERIOD_MS;
    in.yaw10 = yaw0 + sign * yaw;
    in.gz_dps10 = (int16_t)(sign * rate);
    in.dist_mm += mm;
    in.mask = mask;
    in.position = sensor_math_mask_position(mask);
    follow_step(&c, &in);
}

static void start(int b, int shortcut, int arc, int late)
{
    memset(&in, 0, sizeof(in));
    in.calibrated = in.right_channel = 8;
    in.gyro_ok = 1;
    in.yaw10 = yaw0;
    in.dist_mm = mm0;
    in.now = UINT32_MAX - 700;
    follow_init(&c, in.now);
    c.mirror = (uint8_t)b;
    c.shortcut_en = (uint8_t)shortcut;
    c.arc_en = (uint8_t)arc;
    assert(follow_start(&c, &in));
    for (int i=0; i<(late ? 80 : 35); ++i) sample(4, 0, 0, late ? 0 : 0x18);
    check("PRE_UP_39");
}

static void turn(int before, int goal)
{
    assert(c.state == FC_CORNER_WAIT && !c.turn_arc && c.left == MOTOR_BRAKE_PWM);
    for (unsigned i=0; i<CORNER_PAUSE_MS/10; ++i) sample(i<5 ? 3 : 0, before, 0, 0);
    assert(c.state == FC_PIVOT && c.turn_target10 == goal-before);
    for (int y=before+10; y<=goal-100; y+=10) sample(0,y,1400,0x18);
    assert(c.state == FC_PIVOT);
    sample(0,goal-90,1400,0);
    assert(c.state == FC_SETTLE && c.left == MOTOR_BRAKE_PWM);
    for (unsigned i=0; i<SETTLE_WAIT_MS/10; ++i) sample(0,goal-10,0,0x01);
    assert(c.line_yaw == c.start_yaw10-goal);
}

static void pair(int b, int shortcut, int arc, int late)
{
    const uint8_t edge = b ? 0xc0 : 0x03;
    start(b, shortcut, arc, late);
    while (in.dist_mm-mm0 < 340) sample(4,0,0,0x18);
    /* 19:35:33 had a long stretch of all-blue well before the actual edge. */
    for (int i=0;i<25;++i) sample(4,0,0,0);
    check("PRE_UP_39");
    sample(4,0,0,edge);
    sample(4,0,0,0);
    for (int i=0;i<3;++i) sample(4,0,0,b ? 0x03 : 0xc0);
    while (in.dist_mm-mm0 < 516) sample(4,0,0,0x18);
    check("PRE_UP_39");
    sample(4,0,0,edge);
    assert(c.left == c.right);
    sample(4,10,0,edge);
    check("PRE_ALIGN_1");
    sample(PRE_ALIGN_MM - 1,90,0,0);
    check("PRE_ALIGN_1");
    sample(1,90,0,0);
    turn(90,450);
    check("PRE_DIAG_15");
    assert(c.state == FC_PUSH);
    int base_mm = in.dist_mm;
    for (int i=0;i<20;++i) {
        sample(5,450,0,(i%2) ? edge : 0);
        assert(c.left == c.right);
    }
    check("PRE_ALIGN_2");
    assert(c.left == 260);
    for (int i=0;i<7;++i) sample(5,470,0,0xff);
    turn(470,900);
    assert(in.dist_mm-base_mm == 150 && c.turns == 2);
    check("PRE_TO_FORK");
    assert(!c.reacquiring);
}

static void fork_entry(int b)
{
    const uint8_t arm = b ? 0xf8 : 0x1f;
    for (int i=0;i<5;++i) sample(3,900,0,arm); /* too early */
    for (int i=0;i<12;++i) sample(3,900,0,0x18);
    for (int i=0;i<4;++i) sample(3,900,0,b ? 0x1f : 0xf8);
    for (int i=0;i<10;++i) sample(3,900,0,0);
    check("PRE_TO_FORK");
    sample(3,900,0,arm);
    sample(3,900,0,arm);
    check("FORK_ALIGN");
    assert(c.fork_mm == in.dist_mm);
}

static void path(int b, int shortcut, int arc, int late)
{
    pair(b,shortcut,arc,late);
    fork_entry(b);
    for (int j=0;j<14;++j) sample(5,900,0,0);
    if (!shortcut) {
        check("UBEND_IN_R90");
        assert(c.turn_arc == arc);
        return;
    }
    check("TOP_60CM_JUMP");
    sample(5,920,0,0);
    assert(c.left < c.right && c.line_yaw == c.start_yaw10-900);
    while (in.dist_mm-c.fork_mm < 545) sample(5,900,0,0x18);
    for (int j=0;j<6;++j) sample(5,900,0,0xf8);
    /* A narrow crossing lasting more than three frames is still too short. */
    for (int j=0;j<5;++j) sample(5,900,0,0x18);
    sample(5,900,0,0);
    while (in.dist_mm-c.fork_mm < (late ? 680 : 605)) sample(5,900,0,0);
    check("TOP_60CM_JUMP");
    for (int j=0;j<6;++j) sample(5,900,0,0x18);
    check("TO_TRI_CROSS");
    while (in.dist_mm-c.fork_mm < 1025) sample(5,900,0,0x18);
    sample(5,900,0,0xff);
    sample(5,900,0,0xff);
    check("TO_TRI_CROSS");  /* old stop near 1030 mm is before the search window */
    while (in.dist_mm-c.fork_mm < (late ? 1530 : 1470)) sample(5,900,0,0x18);
    sample(5,900,0,0xff);
    sample(5,900,0,0xff);
    check("TRI_CROSS_1");
}

static void stopped(fc_reason_t why)
{
    assert(c.state == FC_STOP && c.why == why && !c.left && !c.right);
}

static void guards(void)
{
    start(0,1,0,0);
    sample(490,0,0,0x18);
    stopped(WHY_PRE_EDGE);
    start(1,1,0,0);
    in.gyro_ok = 0;
    sample(0,0,0,0);
    stopped(WHY_OPEN_IMU);
    assert(!follow_start(&c,&in));
    pair(1,1,0,0);
    for (int j=0;j<65;++j) sample(4,900,0,0);
    stopped(WHY_FORK);
    pair(0,1,0,0);
    fork_entry(0);
    sample(70,960,0,0);
    stopped(WHY_TURN_ANGLE);
    pair(1,1,0,0);
    fork_entry(1);
    sample(70,900,0,0);
    for (int j=0;j<220;++j) sample(0,900,0,0);
    stopped(WHY_LANDING);
    pair(1,1,0,0);
    fork_entry(1);
    sample(70,900,0,0);
    sample(530,900,0,0x18);
    for (int i=0;i<8;++i) sample(4,900,0,0x18);
    check("TO_TRI_CROSS");
    sample(FORK_TO_X_MAX_MM - (in.dist_mm - c.fork_mm),900,0,0x18);
    stopped(WHY_CROSS);
}

int main(void)
{
    for (int b=0;b<2;++b)
        for (int shortcut=0;shortcut<2;++shortcut)
            for (int arc=0;arc<2;++arc)
                for (int late=0;late<2;++late) path(b,shortcut,arc,late);
    guards();
    puts("PASS 16 opening scenarios: A/B, delayed exit, double 45, shortcut/U, ARC isolation, guards");
    return 0;
}
