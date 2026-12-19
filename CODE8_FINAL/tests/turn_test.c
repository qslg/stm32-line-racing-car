/* Host only, run from CODE8_FINAL:
 * gcc -std=c99 -Wall -Wextra -Werror tests/turn_test.c App/follow_core.c
 *     App/sensor_math.c App/final_course.c -o Objects/turn_test.exe
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../App/follow_core.h"
#include "../App/sensor_math.h"

static follow_t car;
static follow_input_t in;

static void start(int mirror, int dorm, uint32_t time)
{
    memset(&in, 0, sizeof(in));
    in.now = time;
    in.gyro_ok = 1;
    in.calibrated = in.right_channel = 8;
    follow_init(&car, time);
    car.mirror = (uint8_t)mirror;
    car.free_follow = (uint8_t)dorm;
    assert(follow_start(&car, &in));
}

static void tick(uint8_t mask)
{
    in.now += CONTROL_PERIOD_MS;
    in.mask = mask;
    in.position = sensor_math_mask_position(mask);
    follow_step(&car, &in);
}

static void run(int ms, uint8_t mask)
{
    for (; ms > 0; ms -= CONTROL_PERIOD_MS) tick(mask);
}

static uint16_t node(const char *name)
{
    for (uint16_t i = 0; i < car.total_steps; ++i) {
        if (!strcmp(final_course_get(car.shortcut_en, car.grid_plan, i, car.mirror)->name, name)) return i;
    }
    assert(0);
    return 0;
}

/* Inject an encoder measurement at the end of the preceding alignment step.
 * Use the real map, WAIT_T, gyro origin, and mirrored input conversion. */
static void pivot(const char *align, int mirror)
{
    start(mirror, 0, UINT32_MAX - 250);
    car.step_idx = node(align);
    in.dist_mm = final_course_get(1, 0, car.step_idx, car.mirror)->min_mm;
    in.yaw10 = 100;
    car.last_white_at -= 1000;
    tick(0);
    assert(car.state == FC_CORNER_WAIT && car.left == MOTOR_BRAKE_PWM);
    run(CORNER_PAUSE_MS, 0);
    assert(car.state == FC_PIVOT && car.turn_gyro && !car.turn_arc);
}

/* angle and rate positive along commanded turn, including mirrored track. */
static void turn(int angle, int rate, uint8_t mask)
{
    int sign = car.turn_dir * (car.mirror ? 1 : -1);
    in.yaw10 = 100 + sign * angle;
    in.gz_dps10 = (int16_t)(sign * rate);
    tick(mask);
}

static void finish_settle(int angle, uint8_t mask)
{
    for (unsigned i=0; i<SETTLE_WAIT_MS/10; ++i) turn(angle, 0, mask);
}

static void prediction(void)
{
    for (int b=0; b<2; ++b) {
        /* 普通相对 45° 与接线用九宫格入口测。起点的累计角见 opening_test。 */
        pivot("GRID_ENTRY_ALIGN", b);
        assert(car.turn_target10 == 450);
        run(90, 0);
        assert(car.left > PIVOT_KICK_PWM && car.left <= PIVOT_MAX_PWM);
        turn(25, 300, 0);
        assert(car.left == PIVOT_PWM && car.right == -PIVOT_PWM);
        turn(280, -2000, 0);
        assert(car.state == FC_PIVOT);
        turn(280, 500, 0x18);
        assert(car.state == FC_PIVOT);
        turn(280, 2000, 0);
        assert(car.state == FC_SETTLE && car.left == MOTOR_BRAKE_PWM);
        finish_settle(450, 0);
        assert(car.state == FC_LINE && car.last_white_at == in.now && car.turns == 1);
        run(40, 0);
        assert(car.state == FC_LINE && car.left == 240 && car.right == 240);
        run(40, b ? 0x80 : 0x01);
        assert(car.left > 0 && car.right < 0 && car.reacquiring);
        in.gz_dps10 = b ? 800 : -800;
        run(20, 0x18);
        assert(car.reacquiring);
        in.gz_dps10 = 0;
        run(20, 0x18);
        assert(car.state == FC_LINE && !car.reacquiring);
        in.dist_mm += GRID_STEP_MIN_MM;
        run(20, 0xF8);
        assert(car.state == FC_PUSH);
    }
    pivot("HEX_EXIT_IN_ALIGN", 0);
    turn(30, 2700, 0);
    assert(car.state == FC_PIVOT);
    turn(90, 2700, 0);
    assert(car.state == FC_SETTLE);
}

static void trim(void)
{
    for (int sign=-1; sign<=1; sign+=2) {
        pivot("TRI_ALIGN_1", 1);
        assert(car.turn_dir == -1 && car.turn_target10 == 1200);
        turn(980, 2700, 0);
        assert(car.state == FC_SETTLE);
        finish_settle(1200 - sign*100, 0x01);
        assert(car.state == FC_SETTLE && car.settle_nudge == (sign == 1 ? 1 : 3));
        turn(1200 - sign*100, 0, 0x01);
        assert(car.left == -sign * PIVOT_SLOW_FLOOR);
        turn(1200 - sign*40, sign*500, 0);
        assert(car.settle_nudge == 2 && car.left == MOTOR_BRAKE_PWM);
        finish_settle(1200, 0);
        assert(car.state == FC_LINE && !car.left && !car.right);
        run(30, 0);
        assert(car.state == FC_LINE && car.reacquiring);
        run(40, 0x01);
        assert(car.left < 0 && car.right > 0);
        run(20, 0x18);
        assert(!car.reacquiring);
    }
    pivot("POST_ALIGN1", 0);
    turn(900, 0, 0);
    finish_settle(1080, 0x80);
    run(SETTLE_NUDGE_MAX_MS, 0x80);
    assert(car.left == MOTOR_BRAKE_PWM);
    run(SETTLE_WAIT_MS, 0x80);
    assert(car.state == FC_STOP && car.why == WHY_TURN_ANGLE);
}

static void guards(void)
{
    pivot("GRID_ENTRY_ALIGN", 0);
    turn(800, 0, 0x18);
    assert(car.state == FC_STOP && car.why == WHY_TURN_ANGLE);
    pivot("POST_ALIGN1", 0);
    run(PIVOT_TIMEOUT_MS, 0);
    assert(car.state == FC_STOP && car.why == WHY_TURN_TIMEOUT && !car.left && !car.right);
    pivot("POST_ALIGN1", 0);
    in.gyro_ok = 0;
    run(190, 0);
    assert(!car.turn_gyro && car.state == FC_PIVOT);
    tick(0x18);
    assert(car.state == FC_SETTLE);
    run(SETTLE_WAIT_MS + 20, 0x18);
    assert(car.state == FC_LINE && !car.reacquiring);
    pivot("GRID_ENTRY_ALIGN", 0);
    turn(450, 0, 0);
    finish_settle(450, 0);
    in.dist_mm += 55;
    run(100, 0);
    assert(car.state == FC_LINE && car.reacquiring);
    in.dist_mm += 90;
    tick(0);
    assert(car.state == FC_STOP && car.why == WHY_NO_LINE);
    pivot("TRI_ALIGN_1", 0);
    turn(1200, 0, 0);
    finish_settle(1200, 0);
    run(GAP_HOLD_MS, 0x80);
    assert(car.state == FC_STOP && car.why == WHY_NO_LINE);
    pivot("TRI_ALIGN_1", 0);
    turn(1200, 0, 0);
    finish_settle(1200, 0);
    turn(1460, 500, 0x80);
    assert(car.state == FC_STOP && car.why == WHY_TURN_ANGLE);
    pivot("HEX_EXIT_IN_ALIGN", 0);
    turn(250, 0, 0);
    finish_settle(250, 0);
    assert(car.state == FC_PUSH && !strcmp(follow_step_name(&car), "HEX_EXIT_DROP_13"));
    in.dist_mm += 70 - 1;
    run(20, 0xF8);
    assert(car.state == FC_PUSH);
    in.dist_mm++;
    tick(0);
    assert(car.state == FC_CORNER_WAIT && !strcmp(follow_step_name(&car), "HEX_EXIT_R90"));
}

static void jump(void)
{
    for (int land=0; land<2; ++land) {
        start(0,0,0);
        car.step_idx = node("FORK_ALIGN");
        in.yaw10 = car.line_yaw = -900;
        in.dist_mm = 70;
        tick(0);
        assert(car.state == FC_JUMP);
        run(1000, 0);
        in.dist_mm = SHORTCUT_MIN_MM;
        if (land) {
            run(50, 0x01);
            assert(car.state == FC_JUMP);
            in.dist_mm += JUMP_VERIFY_MM;
            tick(0x01);
        } else {
            in.dist_mm = SHORTCUT_MAX_MM;
            tick(0);
            assert(car.state == FC_STOP && car.why == WHY_LANDING);
            continue;
        }
        assert(car.state == FC_LINE && car.last_white_at == in.now);
        run(30,0x01);
        assert(car.right < 0 && car.left > 0);
        run(20,0x18);
        assert(!car.reacquiring);
    }
}

static void dorm(void)
{
    start(0,1,0);
    run(150,0x18);
    run(40,0x1F);
    tick(0x10);
    run(50,0);
    assert(car.left == 380 && car.right == -180);
    run(50,0x18);
    assert(car.left > 0 && car.right > 0);
    run(80,0x80);
    run(50,0);
    assert(car.left == -180 && car.right == 380);
    run(GAP_HOLD_MS-50,0);
    assert(car.state == FC_STOP && car.why == WHY_NO_LINE);
    start(0,1,0);
    run(50,0x18);
    run(50,0);
    assert(car.left == car.right && car.left > 0);
}

/* Measured masks and synthetic distances. The following tests check decisions,
 * not a prediction of the next physical trajectory. */
static void field_regression(void)
{
    const int ref[2][3] = {{630,925,1365},{685,910,1480}};
    const int early[] = {180,210,245}, late[] = {170,180,235};
    const char *dash[] = {"ANTI_DASH_DOWN80", "ANTI_DASH_RIGHT70", "POST_UP_140"};
    for (int b=0; b<2; ++b) {
        for (unsigned j=0; j<3; ++j) {
            start(b,0,0);
            car.step_idx = node(dash[j]);
            const final_step_t *s = final_course_get(1,0,car.step_idx, car.mirror);
            assert(s->min_mm == ref[b][j] - 137 - early[j]);
            assert(s->max_mm == ref[b][j] - 137 + late[j]);
            assert((s->flags & FF_SLOW) && (s->flags & FF_ANTI_DASHED));
            car.state = FC_LINE;
            car.reacquiring = 1;
            in.dist_mm = 10;
            run(30,0xc0 | 0x1c);
            assert(!car.reacquiring);
            in.dist_mm = s->min_mm+10;
            run(50,0xc0 | 0x1c);
            run(50,0xe7); /* both dashed and solid light three channels */
            assert(car.state == FC_LINE && !car.evt_hits);
            run(20,0xf8);
            assert(car.state == FC_PUSH);
        }
        start(b,0,0);
        car.step_idx = node("TRI_TO_CROSS2");
        car.state = FC_LINE;
        in.dist_mm = 540;
        tick(0x18);
        assert(car.state == FC_STOP && car.why == WHY_STEP_TIMEOUT);

        /* A wide bar before 90 mm must not contaminate the PD history. */
        start(b,0,0);
        car.step_idx = node("G1_S02");
        car.state = FC_LINE;
        run(30,0x18);
        in.dist_mm = 20;
        run(30,0x7f);
        assert(car.filtered == 0 && car.left == car.right && !car.evt_hits);

        /* A visible edge at 650 ms may resume PD, but cannot count as a node. */
        car.reacquiring = 1;
        car.entered = in.now;
        car.grid_armed = 0;
        run(220,0);
        in.dist_mm = 116;
        run(430,0xc0);
        assert(car.state == FC_LINE && !car.reacquiring && !car.grid_armed);
        run(20,0x18);
        assert(car.grid_armed);
        run(20,0x1f);
        assert(car.state == FC_PUSH);

        /* No new optical event is needed between N and O, even at full white. */
        pivot("HEX_EXIT_IN_ALIGN",b);
        turn(b ? 260 : 250,0,0);
        finish_settle(b ? 260 : 250,0);
        assert(!strcmp(follow_step_name(&car),"HEX_EXIT_DROP_13"));
        in.dist_mm += (b ? 80 : 70)-1;
        run(30,0xff);
        assert(car.state==FC_PUSH);
        ++in.dist_mm;
        tick(0);
        assert(car.state==FC_CORNER_WAIT && !strcmp(follow_step_name(&car),"HEX_EXIT_R90"));

        pivot("HEX_EXIT_IN_ALIGN",b);
        turn(b ? 260 : 250,0,0);
        finish_settle(b ? 260 : 250,0);
        in.gyro_ok = 0;
        tick(0xff);
        assert(car.state == FC_STOP);
    }
}

static void branch_after_k(void)
{
    /* Endpoint uncertainty: retain both the early CAD location and the later
     * photo-4 junction. A white edge alone must not skip the rest of the line. */
    for (int b=0; b<2; ++b) {
        for (int target=0; target<3; ++target) {
            start(b,0,0);
            car.step_idx=node("TO_HEX_ENTRY");
            car.state=FC_LINE;
            in.dist_mm=400;
            run(20,0xff);
            in.dist_mm=500;
            run(30,0x0e);
            run(30,0xe0);
            assert(car.state==FC_LINE && !car.evt_hits);
            in.dist_mm=target==0 ? 613 : 1043;
            run(30,0x18);
            assert(car.state==FC_LINE);
            if (target==2) {
                in.dist_mm=1180;
                run(30,0x18);
                assert(car.state==FC_LINE);
                in.dist_mm=1218;
                tick(0x18);
                assert(car.state==FC_STOP && car.why==WHY_STEP_TIMEOUT);
            } else {
                run(20,b ? 0xf8 : 0x1f);
                assert(car.state==FC_PUSH && !strcmp(follow_step_name(&car),"HEX_TOP_PUSH"));
            }
        }
    }
}

/* Continue from the fork through both X crossings, the selected grid, the
 * dashed U and the polygons. Distances are sensor events, not wheel paths. */
static void connected(int b, unsigned plan, int shift)
{
    /* Independent nominal sensor distances for the A/B fixtures. */
    const struct { const char *name; int mm; } events[] = {
        {"TO_TRI_CROSS",1470}, {"TRI_RIGHT_EDGE",360}, {"TRI_TOP_EDGE",363},
        {"TRI_TO_CROSS2",363}, {"TRI_EXIT_ARM",270}, {"TO_GRID_ENTRY",1363},
        {"POST_U_30",163}, {"ANTI_DASH_DOWN80",(b ? 548 : 493)+shift},
        {"ANTI_DASH_RIGHT70",(b ? 773 : 788)+shift},
        {"POST_UP_140",(b ? 1343 : 1228)+shift}, {"TO_HEX_ENTRY",1043+shift},
        {"HEX_TOP_25",170},
        {"HEX_UP_R1",350}, {"HEX_UP_R2",350}, {"HEX_DN_R1",350}, {"HEX_DN_R2",350},
        {"FINAL_SPRINT",5500}
    };
    start(b,0,0);
    car.grid_plan = (uint8_t)plan;
    car.total_steps = final_course_total(1,plan);
    car.step_idx = node("FORK_ALIGN");
    in.yaw10 = b ? 900 : -900;
    car.line_yaw = -900;
    in.dist_mm = 70;
    tick(0);
    assert(car.state == FC_JUMP);
    for (unsigned k=0;k<14000 && car.state!=FC_STOP;k++) {
        const final_step_t *s = final_course_get(1,plan,car.step_idx, car.mirror);
        assert(s);
        in.gz_dps10 = 0;
        if (car.state == FC_PIVOT || car.state == FC_SETTLE) {
            int sign = car.turn_dir * (b ? 1 : -1);
            int a = car.state == FC_PIVOT ? (int)(in.now-car.entered+10)*2 : car.turn_target10;
            if (a > car.turn_target10) a = car.turn_target10;
            in.yaw10 = (b ? -1 : 1)*car.turn_yaw10 + sign*a;
            tick(0x18);
        } else if (car.state == FC_LINE) {
            int target = s->flags & FF_GRID ? 155 : 0;
            for (unsigned j=0;j<sizeof(events)/sizeof(events[0]);j++)
                if (!strcmp(events[j].name,s->name)) target = events[j].mm;
            assert(target);
            in.dist_mm += 4;
            int d = in.dist_mm - ((s->flags & FF_AFTER_JUMP) ? car.fork_mm : car.step_start_mm);
            tick(d>=target ? 0xff : (s->flags & FF_ANTI_DASHED) ? 0x1b : 0x18);
        } else {
            if (car.state == FC_JUMP || car.state == FC_PUSH) in.dist_mm += 4;
            tick(car.state == FC_JUMP && in.dist_mm < 590 ? 0 : 0x18);
        }
    }
    assert(car.state==FC_STOP && car.why==WHY_FINISH_LINE);
    assert(!strcmp(follow_step_name(&car),"FINAL_SPRINT"));
}

int main(void)
{
    for (int b=0;b<2;++b)
        for (unsigned p=0;p<4;++p)
            for (int offset=-100; offset<=100; offset+=100) connected(b,p,offset);
    puts("PASS 24 connected scenarios from fork to finish, A/B with projection offsets");
    branch_after_k();
    field_regression();
    prediction();
    trim();
    guards();
    jump();
    dorm();
    puts("PASS turn prediction, mirror, trim, edge recovery, guards, jump, dorm");
    return 0;
}
