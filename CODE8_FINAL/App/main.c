#include "car.h"
#include "follow_core.h"
#include "race_profile.h"
#include "sensor_math.h"
#include "trace_buffer.h"
#include "gyro_diag.h"
#include <string.h>

static gyro_run_t heading;
static uint8_t still_ticks;

static follow_t car;
static uint32_t diag_until;
static char diag;
static int32_t diag_el0, diag_er0, diag_yaw0;
static uint8_t detail_pending;
static trace_buffer_t trace;
static uint8_t recording, dumping;
static uint32_t trace_at;
static char cmd_buf[48];
static uint8_t cmd_len;
static uint8_t cmd_mode;

typedef struct {
    uint8_t  active;
    uint32_t start_ms;
    uint32_t end_ms;
    uint32_t run_samples;
    uint32_t line_samples;
    uint32_t pwm_samples;
    uint32_t yaw_d2_count;
    uint32_t line_pos2_sum;
    uint32_t all_pos2_sum;
    uint32_t yaw_d2_sq_sum;
    int32_t  pwm_sum;
    int32_t  dist_mm;
    int32_t  prev_yaw1;
    int32_t  prev_yaw2;
    uint8_t  yaw_hist_cnt;
    uint16_t step_idx;
    uint16_t total_steps;
    uint8_t  stop_reason;
} run_stats_t;

static run_stats_t run_stats;
static uint32_t stats_at;

/* 左右轮编码器速度闭环 PI 状态（默认开启，蓝牙按 v 可一键开关对比） */
static uint8_t g_vel_pid_en = 1;
static int32_t g_prev_el, g_prev_er;
static int32_t g_vl_ticks, g_vr_ticks;
static int32_t g_vel_int_l, g_vel_int_r;
static int16_t g_vel_prev_cmd_l, g_vel_prev_cmd_r;

static int16_t limit(int32_t x, int16_t lo, int16_t hi)
{ return x < lo ? lo : x > hi ? hi : (int16_t)x; }

static uint8_t parse_next_int(const char **p, int32_t *out)
{
    const char *s = *p;
    int32_t sign = 1, val = 0;
    uint8_t digits = 0;
    while (*s == ' ' || *s == '\t' || *s == ',') ++s;
    if (*s == '-') { sign = -1; ++s; }
    else if (*s == '+') { ++s; }
    while (*s >= '0' && *s <= '9') {
        val = val * 10 + (*s - '0');
        digits = 1;
        ++s;
    }
    if (!digits) return 0;
    *out = val * sign;
    *p = s;
    return 1;
}

static void bt_send_u32(uint32_t v)
{
    char buf[12];
    uint8_t n = 0;
    if (v == 0u) {
        bt_send_char('0');
        return;
    }
    while (v > 0u && n < (uint8_t)sizeof(buf)) {
        buf[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (n > 0u) {
        bt_send_char(buf[--n]);
    }
}

static void stats_reset(uint32_t now)
{
    run_stats_t zero = {0};
    run_stats = zero;
    run_stats.active = 1u;
    run_stats.start_ms = now;
    run_stats.end_ms = now;
    stats_at = now - 20u;
}

static void stats_finish(uint32_t now, int32_t dist_mm)
{
    if (!run_stats.active) return;
    run_stats.end_ms = now;
    run_stats.dist_mm = dist_mm;
    run_stats.step_idx = car.step_idx;
    run_stats.total_steps = car.total_steps;
    run_stats.stop_reason = (uint8_t)car.why;
    run_stats.active = 0u;
}

static void stats_update(const follow_input_t *in)
{
    int32_t pos;
    uint32_t pos2;
    int16_t l, r;

    if (!run_stats.active) return;
    if (car.state == FC_STOP) {
        stats_finish(in->now, in->dist_mm);
        return;
    }
    if (car.state == FC_WAIT) return;
    if (in->now - stats_at < 20u) return;
    stats_at = in->now;

    run_stats.end_ms = in->now;
    run_stats.dist_mm = in->dist_mm;
    run_stats.step_idx = car.step_idx;
    run_stats.total_steps = car.total_steps;
    run_stats.run_samples++;

    pos = (int32_t)in->position;
    pos2 = (uint32_t)(pos * pos);
    if (run_stats.all_pos2_sum <= 0xFFFFFFFFu - pos2) {
        run_stats.all_pos2_sum += pos2;
    }

    if (car.state == FC_LINE) {
        run_stats.line_samples++;
        if (run_stats.line_pos2_sum <= 0xFFFFFFFFu - pos2) {
            run_stats.line_pos2_sum += pos2;
        }
        if (run_stats.yaw_hist_cnt >= 2u) {
            int32_t d2 = in->yaw10 - 2 * run_stats.prev_yaw1 + run_stats.prev_yaw2;
            uint32_t d2_sq;
            if (d2 > 300) d2 = 300;
            else if (d2 < -300) d2 = -300;
            d2_sq = (uint32_t)(d2 * d2);
            if (run_stats.yaw_d2_sq_sum <= 0xFFFFFFFFu - d2_sq) {
                run_stats.yaw_d2_sq_sum += d2_sq;
            }
            run_stats.yaw_d2_count++;
        }
        run_stats.prev_yaw2 = run_stats.prev_yaw1;
        run_stats.prev_yaw1 = in->yaw10;
        if (run_stats.yaw_hist_cnt < 2u) run_stats.yaw_hist_cnt++;
    } else {
        run_stats.yaw_hist_cnt = 0u;
    }

    l = motor_get_left();
    r = motor_get_right();
    if (l > -700 && l < 700 && r > -700 && r < 700) {
        run_stats.pwm_sum += (l + r) / 2;
        run_stats.pwm_samples++;
    }
}

static void send_run_summary(void)
{
    uint32_t dur_ms = (run_stats.end_ms >= run_stats.start_ms)
                    ? (run_stats.end_ms - run_stats.start_ms) : 0u;
    bt_send_str("#SUM,"); bt_send_u32(dur_ms);
    bt_send_char(','); bt_send_u32(run_stats.run_samples);
    bt_send_char(','); bt_send_u32(run_stats.line_samples);
    bt_send_char(','); bt_send_u32(run_stats.line_pos2_sum);
    bt_send_char(','); bt_send_u32(run_stats.all_pos2_sum);
    bt_send_char(','); bt_send_u32(run_stats.yaw_d2_count);
    bt_send_char(','); bt_send_u32(run_stats.yaw_d2_sq_sum);
    bt_send_char(','); bt_send_u32(run_stats.pwm_samples);
    bt_send_char(','); bt_send_num(run_stats.pwm_sum);
    bt_send_char(','); bt_send_num(run_stats.dist_mm);
    bt_send_char(','); bt_send_u32((uint32_t)run_stats.step_idx);
    bt_send_char(','); bt_send_u32((uint32_t)run_stats.total_steps);
    bt_send_char(','); bt_send_str(follow_reason_name((fc_reason_t)run_stats.stop_reason));
    bt_send_str("\r\n");
}

static void send_ml_params(const char *tag)
{
    bt_send_str(tag);
    bt_send_str(" KP="); bt_send_num(car.line_kp);
    bt_send_str(" KD="); bt_send_num(car.line_kd);
    bt_send_str(" KNL="); bt_send_num(car.line_knl);
    bt_send_str(" KGZ="); bt_send_num(car.line_kgz);
    bt_send_str(" BASE="); bt_send_num(car.base);
    bt_send_str(" SPRINT="); bt_send_num(car.sprint_pwm);
    bt_send_str(" PIV="); bt_send_num(car.pivot_pwm);
    bt_send_str("\r\n");
}

static uint8_t saved_fast; /* RESET 比赛档，冷上电蓝牙调试总是从 OFF 开始 */

static const char *fast_name(uint8_t mode)
{
    return mode == FAST_FULL ? "FULL" : (mode == FAST_END ? "END" : "OFF");
}

static void send_final_cfg(void)
{
    bt_send_str("CFG TRACK="); bt_send_str(car.mirror ? "B_MIRROR" : "A_NORMAL");
    bt_send_str(" GRID="); bt_send_str(final_grid_plan_name(car.grid_plan));
    bt_send_str(" JUMP="); bt_send_str(car.shortcut_en ? "ON(60cm)" : "OFF(U-BEND)");
    bt_send_str(" MODE="); bt_send_str(car.free_follow ? "FREE_FOLLOW" : "FINAL_RACE");
    bt_send_str(" TURN="); bt_send_str(car.arc_en ? "ARC" : "STOP_PIVOT");
    bt_send_str(" SWAP="); bt_send_str(MOTOR_SWAP_LR ? "1" : "0");
    bt_send_str(" GZINV="); bt_send_str(GYRO_Z_INVERT ? "1" : "0");
    bt_send_str(" HDG=1 PIVREV=2 GT=1 PRE=3 MAP=1216 HEX=1217");
    bt_send_str(" SPD=1218 FAST="); bt_send_str(fast_name(car.fast_mode));
    bt_send_str(" RST_FAST="); bt_send_str(fast_name(saved_fast));
    bt_send_str(" VEL="); bt_send_num(g_vel_pid_en);
    bt_send_str(" NO_MM="); bt_send_num(car.mirror ? TRACK_B_NO_MM : TRACK_A_NO_MM);
    bt_send_str(" GRID_MM="); bt_send_num(GRID_PITCH_MM);
    bt_send_str(" PASS_MM="); bt_send_num(GRID_PASS_PUSH_MM);
    bt_send_str("\r\n");
}

static void vel_pid_reset(void);

static void start_bt_run(follow_input_t *in, uint16_t test_mm)
{
    if (dumping) {
        bt_send_str("GO refused: trace_dump_in_progress\r\n");
    } else {
        int16_t gz = mpu_get_gz_dps10();
        if (!test_mm && mpu_is_ok() && (gz > 15 || gz < -15)) {
            mpu_calibrate();
            in->now = millis();
            in->gyro_ok = mpu_is_ok();
            in->yaw10 = mpu_get_yaw_deg10();
        }
        if (follow_start_shape(in->calibrated, in->right_channel)) {
            enc_reset();
            g_prev_el = g_prev_er = 0;
            g_vl_ticks = g_vr_ticks = 0;
            vel_pid_reset();
            in->dist_mm = 0;
        }
        if (test_mm ? follow_grid_start(&car, in, test_mm) : follow_start(&car, in)) {
            trace_reset(&trace); recording = 1; dumping = 0; trace_at = in->now - 20u;
            stats_reset(in->now);
            bt_send_str("GO PWM="); bt_send_num(car.base);
            bt_send_str(" SPRINT="); bt_send_num(car.sprint_pwm);
            bt_send_str(" TRACK="); bt_send_str(car.mirror ? "B_MIRROR" : "A_NORMAL");
            bt_send_str(" GRID="); bt_send_str(final_grid_plan_name(car.grid_plan));
            if (test_mm) { bt_send_str(" TEST_MM="); bt_send_num(test_mm); }
            bt_send_str(" FAST="); bt_send_str(fast_name(test_mm ? FAST_OFF : car.fast_mode));
            bt_send_str(" HEX=1217 NEXT="); bt_send_str(follow_step_name(&car));
            bt_send_str("\r\n");
        } else {
            bt_send_str("GO refused: "); bt_send_str(follow_reason_name(car.why)); bt_send_str("\r\n");
        }
    }
}

static void handle_tune_line(const char *line, uint8_t stopped, follow_input_t *in)
{
    /* 绝对设档，重复发送不会反向切换。只允许停车设置，a 另行保存。 */
    if (line[0] == 'F') {
        if (!stopped || diag || dumping || strlen(line) != 2u ||
            line[1] < '0' || line[1] > '2' ||
            (line[1] != '0' && (!g_vel_pid_en || car.free_follow || car.arc_en ||
                                car.sprint_pwm != SPRINT_PWM))) {
            bt_send_str("FAST refused: check_idle_vel_mode_sprint\r\n");
        } else {
            car.fast_mode = (uint8_t)(line[1] - '0');
            send_final_cfg();
        }
        return;
    }
    if (line[0] == 'N') {
        int plan = strlen(line) == 4u ? grid_ticket_plan(line + 1) : -1;
        if (!stopped || diag || dumping || plan < 0) {
            bt_send_str("GRID refused: check_plan_idle\r\n");
        } else {
            car.grid_plan = (uint8_t)plan;
            send_final_cfg();
        }
        return;
    }
    if (line[0] == 'X') {
        uint16_t mm = grid_request_mm(line, car.grid_plan, car.mirror);
        if (!mm || !stopped || diag || dumping || car.arc_en || car.free_follow) {
            bt_send_str("GO refused: grid_check_plan_lane_mode\r\n");
        } else if (!in->gyro_ok || still_ticks < 30u) {
            bt_send_str("GO refused: grid_check_still_imu\r\n");
        } else {
            start_bt_run(in, mm);
        }
        return;
    }
    if (line[0] == 'H') {
        int32_t goal = gyro_goal(line);
        if (!goal || !stopped || diag || dumping || !in->gyro_ok || still_ticks < 30u) {
            bt_send_str("HDG REFUSED check_idle_imu\r\n");
            return;
        }
        diag_el0 = enc_get_left();
        diag_er0 = enc_get_right();
        diag_yaw0 = in->yaw10;
        vel_pid_reset();
        gyro_begin(&heading, in->now, goal);
        diag = 'H';
        bt_send_str("HDG START "); bt_send_num(goal); bt_send_str("\r\n");
        return;
    }
    if (line[0] == 'Q' || line[0] == 'q') {
        send_ml_params("ML_PARAM");
        send_final_cfg();
        return;
    }
    if (line[0] == 'R' || line[0] == 'r' || line[0] == 'S' || line[0] == 's') {
        send_run_summary();
        return;
    }
    if (line[0] == 'P' || line[0] == 'p') {
        const char *p = line + 1;
        int32_t kp, kd, knl, kgz, base;
        if (!stopped || diag) {
            bt_send_str("ML_ERR not_stopped\r\n");
            return;
        }
        if (!parse_next_int(&p, &kp) || !parse_next_int(&p, &kd) ||
            !parse_next_int(&p, &knl) || !parse_next_int(&p, &kgz) ||
            !parse_next_int(&p, &base)) {
            bt_send_str("ML_ERR bad_args\r\n");
            return;
        }
        car.line_kp = limit(kp, LINE_KP_MIN, LINE_KP_MAX);
        car.line_kd = limit(kd, LINE_KD_MIN, LINE_KD_MAX);
        car.line_knl = limit(knl, LINE_KNL_MIN, LINE_KNL_MAX);
        car.line_kgz = limit(kgz, LINE_KGZ_MIN, LINE_KGZ_MAX);
        car.base = limit(base, FOLLOW_MIN_PWM, FOLLOW_MAX_PWM);
        send_ml_params("ML_SET");
    }
}

static void vel_pid_reset(void)
{
    g_vel_int_l = g_vel_int_r = 0;
    g_vel_prev_cmd_l = g_vel_prev_cmd_r = 0;
}

static void vel_pid_sample(int32_t *out_dist_mm)
{
    int32_t el = enc_get_left();
    int32_t er = enc_get_right();
    int32_t avg = (el + er) / 2;
    g_vl_ticks = el - g_prev_el;
    g_vr_ticks = er - g_prev_er;
    g_prev_el = el;
    g_prev_er = er;
    if (out_dist_mm) {
        *out_dist_mm = (avg * 10) / ENC_TICKS_PER_CM;
    }
}

static int16_t vel_pid_step(int16_t cmd, int32_t meas_ticks, int32_t *integ, int16_t *prev_cmd)
{
    int32_t target_x10, meas_x10, err, corr;
    if (cmd == 0) {
        *integ = 0;
        *prev_cmd = 0;
        return 0;
    }
    if ((cmd > 0 && *prev_cmd < 0) || (cmd < 0 && *prev_cmd > 0)) {
        *integ = 0;
    }
    *prev_cmd = cmd;
    target_x10 = ((int32_t)cmd * VEL_TARGET_AT_1000) / 100;
    meas_x10 = meas_ticks * 10;
    err = target_x10 - meas_x10;
    *integ += err;
    if (*integ > VEL_I_LIMIT) *integ = VEL_I_LIMIT;
    else if (*integ < -VEL_I_LIMIT) *integ = -VEL_I_LIMIT;
    corr = (err * VEL_KP + (*integ) * VEL_KI) / 100;
    if (corr > VEL_CORR_MAX) corr = VEL_CORR_MAX;
    else if (corr < -VEL_CORR_MAX) corr = -VEL_CORR_MAX;
    return limit((int32_t)cmd + corr, -DUTY_LIMIT, DUTY_LIMIT);
}

static void drive(int16_t l, int16_t r)
{
    if (l == MOTOR_BRAKE_PWM && r == MOTOR_BRAKE_PWM) {
        vel_pid_reset();
        motor_brake_all();
        return;
    }
    if (l == 0 && r == 0) {
        vel_pid_reset();
        motor_stop_all();
        return;
    }
    if (g_vel_pid_en) {
        l = vel_pid_step(l, g_vl_ticks, &g_vel_int_l, &g_vel_prev_cmd_l);
        r = vel_pid_step(r, g_vr_ticks, &g_vel_int_r, &g_vel_prev_cmd_r);
    } else {
        l = limit((int32_t)l * LEFT_TRIM / 1000, -DUTY_LIMIT, DUTY_LIMIT);
        r = limit((int32_t)r * RIGHT_TRIM / 1000, -DUTY_LIMIT, DUTY_LIMIT);
    }
    motor_set(0, l); motor_set(1, l);
    motor_set(2, r); motor_set(3, r);
}

static void commands(follow_input_t *in)
{
    char ch;
    while (bt_getc(&ch)) {
        uint8_t stopped = (uint8_t)(car.state == FC_WAIT || car.state == FC_STOP);
        if (diag == 'H') {
            if (ch == '?') heading.link = in->now;
            if (ch != 's' && ch != 'S') continue;
            vel_pid_reset();
            bt_send_str("HDG ABORT user\r\n");
        }
        if ((ch == 's' || ch == 'S') && !(stopped && cmd_mode)) {
            cmd_mode = 0; cmd_len = 0;
            diag = 0; motor_stop_all();
            if (car.state != FC_STOP) follow_stop(&car, WHY_USER, in->now);
            stats_finish(in->now, in->dist_mm);
            while (bt_getc(&ch)) {}
            break;
        }
        if (cmd_mode) {
            if (ch == '\r' || ch == '\n') {
                cmd_buf[cmd_len] = '\0';
                handle_tune_line(cmd_buf, stopped, in);
                cmd_mode = 0;
                cmd_len = 0;
            } else if (cmd_len < (uint8_t)(sizeof(cmd_buf) - 1u)) {
                cmd_buf[cmd_len++] = ch;
            } else {
                cmd_mode = 0;
                cmd_len = 0;
            }
            continue;
        }
        if (ch == '!') {
            cmd_mode = 1;
            cmd_len = 0;
            continue;
        }
        if ((ch == 'g' || ch == 'G') && stopped && !diag) {
            start_bt_run(in, 0);
        } else if ((ch == 'm' || ch == 'M') && stopped && !diag) {
            car.fast_mode = FAST_OFF;
            car.mirror = (uint8_t)!car.mirror;
            send_final_cfg();
        } else if ((ch == 'p' || ch == 'P') && stopped && !diag) {
            car.grid_plan = (uint8_t)((car.grid_plan + 1u) % FINAL_GRID_PLANS);
            send_final_cfg();
        } else if ((ch == 'j' || ch == 'J') && stopped && !diag) {
            car.fast_mode = FAST_OFF;
            car.shortcut_en = (uint8_t)!car.shortcut_en;
            send_final_cfg();
        } else if ((ch == 'b' || ch == 'B') && stopped && !diag) {
            car.fast_mode = FAST_OFF;
            car.free_follow = (uint8_t)!car.free_follow;
            send_final_cfg();
        } else if ((ch == 'k' || ch == 'K') && stopped && !diag) {
            car.fast_mode = FAST_OFF;
            car.arc_en = (uint8_t)!car.arc_en;
            send_final_cfg();
        } else if (stopped && !diag && (ch == '(' || ch == ')')) {
            car.fast_mode = FAST_OFF;
            car.sprint_pwm = limit(car.sprint_pwm + (ch == ')' ? 20 : -20), SPRINT_MIN_PWM, SPRINT_MAX_PWM);
            bt_send_str("sprint PWM="); bt_send_num(car.sprint_pwm); bt_send_str("\r\n");
        } else if ((ch == 'c' || ch == 'C') && stopped) {
            diag = 0; motor_stop_all();
            sensor_start_calibration();
            in->calibrated = in->right_channel = in->mask = 0;
            in->position = 0;
            detail_pending = 1;
            bt_send_str("CAL: hold all 8 over blue -> SWEEP_WHITE -> sweep white\r\n");
        } else if ((ch == 'x' || ch == 'X') && stopped && !diag) {
            uint8_t right = sensor_align_right();
            if (right) {
                in->right_channel = right;
                in->mask = sensor_mask();
                in->position = sensor_math_mask_position(in->mask);
                bt_send_str("RIGHT=X"); bt_send_num(right); bt_send_str("\r\n");
            } else bt_send_str("RIGHT refused: need C:8/8 and right 1~2 sensors on white\r\n");
            detail_pending = 1;
        } else if ((ch == 'a' || ch == 'A') && stopped && !diag && !dumping) {
            race_profile_t profile;
            if (in->calibrated != 8u || !in->right_channel) {
                bt_send_str("SAVE refused: need C:8/8 and RIGHT=X1/X8\r\n");
                continue;
            }
            motor_stop_all();
            profile.blue = sensor_blue();
            profile.right_channel = in->right_channel;
            profile.mirror = car.mirror;
            profile.grid_plan = car.grid_plan;
            profile.shortcut_en = car.shortcut_en;
            profile.free_follow = car.free_follow;
            profile.arc_en = car.arc_en;
            profile.fast_mode = car.fast_mode;
            profile.base = car.base;
            profile.sprint_pwm = car.sprint_pwm;
            profile.pivot_pwm = car.pivot_pwm;
            profile.advance_ms = car.advance_ms;
            profile.line_kp = car.line_kp;
            profile.line_kd = car.line_kd;
            profile.line_knl = car.line_knl;
            profile.line_kgz = car.line_kgz;
            if (race_profile_save(&profile)) {
                saved_fast = profile.fast_mode;
                bt_send_str("SAVED! FAST="); bt_send_str(fast_name(saved_fast));
                bt_send_str(" Press STM32 RESET for auto-race (4s).\r\n");
            } else bt_send_str("SAVE_FAILED\r\n");
            break;
        } else if (ch == 'd' || ch == 'D') {
            detail_pending = 1;
            bt_send_str("ACK d\r\n");
        } else if (ch == 'e' || ch == 'E') {
            enc_reset();
            g_prev_el = g_prev_er = 0;
            g_vl_ticks = g_vr_ticks = 0;
            vel_pid_reset();
            bt_send_str("ENC RESET EL:0 ER:0\r\n");
        } else if ((ch == 'v' || ch == 'V') && stopped && !diag) {
            car.fast_mode = FAST_OFF;
            g_vel_pid_en = (uint8_t)!g_vel_pid_en;
            vel_pid_reset();
            bt_send_str("VEL_PID="); bt_send_str(g_vel_pid_en ? "ON\r\n" : "OFF\r\n");
        } else if ((ch == 'z' || ch == 'Z') && stopped && !diag && !dumping) {
            motor_stop_all();
            if (mpu_is_ok()) {
                bt_send_str("GYRO zero: keep still...\r\n");
                mpu_calibrate();
                in->now = millis();
                in->gyro_ok = mpu_is_ok();
                in->yaw10 = mpu_get_yaw_deg10();
                bt_send_str("GYRO zero done\r\n");
            } else bt_send_str("GYRO unavailable\r\n");
        } else if ((ch == 't' || ch == 'T') && stopped && !diag) {
            recording = 0; trace_begin_dump(&trace); dumping = 1;
            bt_send_str("#TRACE t_ms,state,mask_dec,pos,left_pwm,right_pwm,yaw10,gyro_ok,dt_ms,raw_X1_to_X8,step_idx\r\n");
        } else if (stopped && !diag && (ch == '+' || ch == '-')) {
            car.base = limit(car.base + (ch == '+' ? 10 : -10), FOLLOW_MIN_PWM, FOLLOW_MAX_PWM);
            bt_send_str("straight PWM="); bt_send_num(car.base); bt_send_str("\r\n");
        } else if (stopped && !diag && (ch == '[' || ch == ']')) {
            car.pivot_pwm = limit(car.pivot_pwm + (ch == ']' ? 10 : -10), PIVOT_MIN_PWM, PIVOT_MAX_PWM);
            bt_send_str("pivot PWM="); bt_send_num(car.pivot_pwm); bt_send_str("\r\n");
        } else if (stopped && !diag && (ch == ',' || ch == '.')) {
            int16_t step = ch == '.' ? CORNER_ADVANCE_STEP_MS : -CORNER_ADVANCE_STEP_MS;
            car.advance_ms = (uint16_t)limit((int32_t)car.advance_ms + step, 0, CORNER_ADVANCE_MAX_MS);
            bt_send_str("corner advance ms="); bt_send_num(car.advance_ms); bt_send_str("\r\n");
        } else if (stopped && !diag && !dumping && (ch == 'f' || ch == 'l' || ch == 'r' || (ch >= '0' && ch <= '3'))) {
            diag = ch; diag_until = in->now + MOTOR_DIAG_MS;
            diag_el0 = enc_get_left();
            diag_er0 = enc_get_right();
            diag_yaw0 = mpu_get_yaw_deg10();
            vel_pid_reset();
            bt_send_str("TEST 500ms: "); bt_send_char(ch); bt_send_str(" (s cancels)\r\n");
        }
    }
}

static void record_trace(const follow_input_t *in, uint32_t dt, uint8_t changed)
{
    trace_sample_t sample;
    if (!recording) return;
    if (in->now - trace_at < 20u && !changed) return;
    trace_at = in->now;
    sample.t = in->now; sample.yaw10 = in->yaw10;
    sample.left = motor_get_left(); sample.right = motor_get_right();
    sample.dt = dt > 65535u ? 65535u : (uint16_t)dt;
    sample.position = (int8_t)in->position; sample.mask = in->mask; sample.raw = sensor_raw();
    sample.state = (uint8_t)car.state; sample.gyro_ok = in->gyro_ok;
    sample.node = (uint8_t)car.step_idx;
    trace_push(&trace, &sample);
    if (car.state == FC_STOP) recording = 0;
}

static void dump_trace(void)
{
    trace_sample_t s;
    if (!trace_pop(&trace, &s)) {
        dumping = 0; bt_send_str("#TRACE END\r\n"); return;
    }
    bt_send_str("#T,"); bt_send_num((int32_t)s.t);
    bt_send_char(','); bt_send_num(s.state);
    bt_send_char(','); bt_send_num(s.mask);
    bt_send_char(','); bt_send_num(s.position);
    bt_send_char(','); bt_send_num(s.left);
    bt_send_char(','); bt_send_num(s.right);
    bt_send_char(','); bt_send_num(s.yaw10);
    bt_send_char(','); bt_send_num(s.gyro_ok);
    bt_send_char(','); bt_send_num(s.dt);
    bt_send_char(','); bt_send_sensor_bits(s.raw); bt_send_char(','); bt_send_num(s.node); bt_send_str("\r\n");
}

static void heading_output(const follow_input_t *in, uint32_t dt)
{
    uint32_t now = in->now;
    int32_t l = enc_get_left()-diag_el0, r = enc_get_right()-diag_er0;
    int32_t yaw = in->yaw10-diag_yaw0;
    int16_t pl, pr;
    if (!heading.reason) {
        heading.reason = dt > CONTROL_MAX_DT_MS ? "timing" :
            gyro_step(&heading, now, l, r, yaw, in->gz_dps10, in->gyro_ok);
        if (heading.reason) {
            motor_stop_all();
            vel_pid_reset();
            heading.stop_at = now;
        }
    }
    if (heading.reason) {
        if (now - heading.stop_at < 300u) return;
        diag = 0;
        bt_send_str("HDG DONE "); bt_send_str(heading.reason);
        bt_send_str(" mm="); bt_send_num(gyro_mm(l,r));
        bt_send_str(" dEL="); bt_send_num(l);
        bt_send_str(" dER="); bt_send_num(r);
        bt_send_str(" dY="); bt_send_num(yaw);
        bt_send_str(" peak="); bt_send_num(heading.peak);
        bt_send_str("\r\n");
        return;
    }
    /* Independent PI targets, feedforward added only to motor duty.
     * Preserve the existing v switch and race parameters. */
    pl = vel_pid_step(heading.left, g_vl_ticks, &g_vel_int_l, &g_vel_prev_cmd_l);
    pr = vel_pid_step(heading.right, g_vr_ticks, &g_vel_int_r, &g_vel_prev_cmd_r);
    pl = limit(pl - heading.left * 5 / 100, 0, DUTY_LIMIT);
    pr = limit(pr + heading.right * 5 / 100, 0, DUTY_LIMIT);
    motor_set(0, pl); motor_set(1, pl);
    motor_set(2, pr); motor_set(3, pr);
    if (now - heading.report >= 100u && bt_tx_idle()) {
        heading.report = now;
        bt_send_str("HDG T "); bt_send_num((int32_t)(now-heading.start));
        bt_send_char(' '); bt_send_num(l); bt_send_char(' '); bt_send_num(r);
        bt_send_char(' '); bt_send_num(yaw); bt_send_char(' '); bt_send_num(in->gz_dps10);
        bt_send_char(' '); bt_send_num(pl); bt_send_char(' '); bt_send_num(pr);
        bt_send_str("\r\n");
    }
}

static void output(uint32_t now)
{
    if (diag) {
        if ((int32_t)(now - diag_until) >= 0) {
            char done_ch = diag;
            diag = 0;
            motor_stop_all();
            vel_pid_reset();
            bt_send_str("TEST DONE "); bt_send_char(done_ch);
            bt_send_str(": dEL="); bt_send_num(enc_get_left() - diag_el0);
            bt_send_str(" dER="); bt_send_num(enc_get_right() - diag_er0);
            bt_send_str(" dY="); bt_send_num(mpu_get_yaw_deg10() - diag_yaw0);
            bt_send_str("\r\n");
            return;
        }
        if (diag == 'f') {
            uint32_t remain = diag_until - now;
            uint32_t elapsed = (remain <= MOTOR_DIAG_MS) ? (MOTOR_DIAG_MS - remain) : 0u;
            int16_t spd = car.base;
            if (elapsed < 100u && spd > 240) {
                spd = (int16_t)(240 + ((int32_t)(spd - 240) * (int32_t)elapsed) / 100);
            }
            drive(spd, spd);
        } else if (diag == 'r') drive(car.pivot_pwm, (int16_t)-car.pivot_pwm);
        else if (diag == 'l') drive((int16_t)-car.pivot_pwm, car.pivot_pwm);
        else { motor_stop_all(); motor_set((uint8_t)(diag - '0'), car.base); }
    } else {
        int16_t l = car.left, r = car.right;
        /* 输出层左右镜像对调，避免污染循迹内部的斜率限幅历史值 */
        if (car.mirror && car.state != FC_STOP && car.state != FC_WAIT &&
            !(l == MOTOR_BRAKE_PWM && r == MOTOR_BRAKE_PWM)) {
            int16_t tmp = l;
            l = r;
            r = tmp;
        }
        drive(l, r);
    }
}

static void telemetry(const follow_input_t *in, uint32_t max_dt)
{
    bt_send_str("T:"); bt_send_num((int32_t)in->now);
    bt_send_char(' '); bt_send_str(follow_state_name(car.state));
    bt_send_str(" RAW:"); bt_send_sensor_bits(sensor_raw());
    bt_send_str(" M:"); bt_send_mask(in->mask);
    bt_send_str(" P:"); bt_send_num(in->mask ? in->position : 999);
    bt_send_str(" C:"); bt_send_num(in->calibrated); bt_send_str("/8");
    bt_send_str(" L:"); bt_send_num(motor_get_left());
    bt_send_str(" R:"); bt_send_num(motor_get_right());
    bt_send_str(" EL:"); bt_send_num(enc_get_left());
    bt_send_str(" ER:"); bt_send_num(enc_get_right());
    bt_send_str(" S:"); bt_send_num(in->dist_mm / 10);
    bt_send_str(" VL:"); bt_send_num(g_vl_ticks);
    bt_send_str(" VR:"); bt_send_num(g_vr_ticks);
    bt_send_str(" Y:"); bt_send_num(in->yaw10);
    bt_send_str(" GZ:"); bt_send_num(in->gz_dps10);
    bt_send_str(" D:"); bt_send_num((int32_t)max_dt);
    if (car.fast_mode && car.fast_extra) { bt_send_str(" ADD:"); bt_send_num(car.fast_extra); }
    bt_send_str(" ST:"); bt_send_num(car.step_idx); bt_send_char('/'); bt_send_num(car.total_steps);
    bt_send_str(" NEXT:"); bt_send_str(follow_step_name(&car));
    if (car.state == FC_STOP) {
        bt_send_str(" WHY:"); bt_send_str(follow_reason_name(car.why));
    }
    bt_send_str("\r\n");
}

int main(void)
{
    uint32_t tick, log_at, blink_at, detail_at, max_dt = 0;
    uint32_t ready_at;
    race_profile_t profile;
    uint8_t pin_reset = race_reset_button();
    uint8_t have_profile = race_profile_load(&profile);
    uint8_t race = (uint8_t)(pin_reset && have_profile);
    uint8_t race_gyro_done = 0;
    fc_state_t last_state;
    uint16_t last_step = 0;

    board_init((uint8_t)!race);
    motor_stop_all();
    if (SystemCoreClock != 72000000UL) {
        while (1) { led_toggle(); delay_ms(120); }
    }

    if (!race) {
        bt_send_str("\r\nLineCar CODE8_FINAL (A/B Mirror + Grid4 + Shortcut + ML !P)\r\n");
        delay_ms(300);
        if (mpu_is_ok()) mpu_calibrate();
    }

    tick = log_at = blink_at = detail_at = millis();
    ready_at = tick;
    follow_init(&car, tick);
    last_state = car.state;

    if (have_profile) {
        sensor_restore_calibration(profile.blue, profile.right_channel);
        car.mirror = profile.mirror;
        car.grid_plan = profile.grid_plan;
        car.shortcut_en = profile.shortcut_en;
        car.free_follow = profile.free_follow;
        car.arc_en = profile.arc_en;
        saved_fast = profile.fast_mode;
        car.fast_mode = race ? saved_fast : FAST_OFF;
        car.base = profile.base;
        car.sprint_pwm = profile.sprint_pwm;
        car.pivot_pwm = profile.pivot_pwm;
        car.advance_ms = profile.advance_ms;
        car.line_kp = profile.line_kp;
        car.line_kd = profile.line_kd;
        car.line_knl = profile.line_knl;
        car.line_kgz = profile.line_kgz;
        if (!race) bt_send_str("Loaded Flash profile. Ready to GO!\r\n");
    } else {
        sensor_restore_calibration(DEFAULT_BLUE_MASK, DEFAULT_RIGHT_CHANNEL);
        if (!race) bt_send_str("Auto-ready BLUE=11111111 RIGHT=X8 (press a to save).\r\n");
    }

    if (!race) {
        send_final_cfg();
        send_ml_params("ML_PARAM");
    }

    while (1) {
        follow_input_t in;
        uint32_t now = millis(), dt = now - tick;
        if (dt < CONTROL_PERIOD_MS) continue;
        tick = now;
        if (dt > max_dt) max_dt = dt;
        in.now = now;
        vel_pid_sample(&in.dist_mm);
        in.mask = sensor_read();
        in.position = sensor_math_mask_position(in.mask);
        in.calibrated = sensor_learned_count();
        in.right_channel = sensor_right_channel();
        mpu_update_10ms();
        if ((car.state == FC_WAIT || car.state == FC_STOP) && !diag) {
            mpu_auto_zero_idle();
        }
        in.gyro_ok = mpu_is_ok();
        in.yaw10 = mpu_get_yaw_deg10();
        in.gz_dps10 = mpu_get_gz_dps10();

        if (race) {
            if (car.state == FC_WAIT) {
                if (!race_gyro_done && now - ready_at >= RACE_CALIB_DELAY_MS) {
                    race_gyro_done = 1;
                    if (mpu_is_ok()) {
                        mpu_calibrate();
                        tick = millis();
                        continue;
                    }
                }
                if (now - ready_at >= RACE_START_DELAY_MS) {
                    if (follow_start_shape(in.calibrated, in.right_channel)) {
                        enc_reset();
                        g_prev_el = g_prev_er = 0;
                        g_vl_ticks = g_vr_ticks = 0;
                        vel_pid_reset();
                        in.dist_mm = 0;
                    }
                    if (!follow_start(&car, &in)) {
                        follow_stop(&car, car.why, now);
                    }
                }
            }
        } else {
            if (!diag && in.gyro_ok && in.gz_dps10 >= -20 && in.gz_dps10 <= 20 &&
                !g_vl_ticks && !g_vr_ticks && dt <= CONTROL_MAX_DT_MS &&
                (car.state == FC_WAIT || car.state == FC_STOP)) {
                if (still_ticks < 30u) ++still_ticks;
            } else still_ticks = 0;
            commands(&in);
            if (in.now != now) {
                now = tick = in.now;
                dt = CONTROL_PERIOD_MS;
            }
        }

        follow_step(&car, &in);
        if (diag == 'H') {
            heading_output(&in, dt);
            if (diag == 'H') continue;
        } else {
            if (dt > CONTROL_MAX_DT_MS && diag) { diag = 0; follow_stop(&car, WHY_TIMING, now); }
            output(now);
        }
        if (!race) {
            record_trace(&in, dt, (uint8_t)(car.state != last_state || car.step_idx != last_step));
            stats_update(&in);
        }
        if (!race && (car.state != last_state || car.step_idx != last_step)) {
            const final_step_t *st = car.free_follow ? NULL :
                (car.grid_test_mm ? grid_test_get(car.grid_plan, car.step_idx) :
                 final_course_get(car.shortcut_en, car.grid_plan, car.step_idx, car.mirror));
            bt_send_str(">> "); bt_send_str(follow_state_name(car.state));
            if (car.state == FC_CORNER_WAIT || car.state == FC_PIVOT) {
                bt_send_str((car.turn_dir > 0) != car.mirror ? " RIGHT" : " LEFT");
            }
            if (car.state == FC_STOP) { bt_send_char(' '); bt_send_str(follow_reason_name(car.why)); }
            bt_send_str(" ["); bt_send_str(follow_step_name(&car)); bt_send_char(']');
            if (st && (st->flags & (FF_OPENING | FF_AFTER_JUMP))) {
                /* 原始物理方向，左正右负。即使 20 ms 黑匣子未收完也能核对转角。 */
                bt_send_str(" DY10="); bt_send_num(in.yaw10 - (car.mirror ? -car.start_yaw10 : car.start_yaw10));
                bt_send_str(" MM="); bt_send_num(in.dist_mm - car.start_mm);
            } else if (st) {
                /* LINE 与 PUSH 的累计里程相减即可复核本段检测距离。 */
                bt_send_str(" MM="); bt_send_num(in.dist_mm - car.start_mm);
            }
            if (car.state == FC_PUSH && car.hex_cut_mm) {
                bt_send_str(" CUT="); bt_send_num(car.hex_cut_mm);
            } else if (car.state == FC_PIVOT && st && (st->flags & FF_HEX_NO_TURN)) {
                bt_send_str(" ANG10="); bt_send_num(car.turn_target10);
            } else if (car.state == FC_LINE && st && st->act == FA_SPRINT_FINISH) {
                bt_send_str(car.sprint_short ? " SEEK=OUT" : " SEEK=IN");
            }
            bt_send_str("\r\n");
            last_state = car.state;
            last_step = car.step_idx;
        }
        if (car.state == FC_WAIT && now - blink_at >= (race ? 100u : 250u)) {
            led_toggle(); blink_at = now;
        }
        else if (car.state == FC_STOP) led_on();
        else if (car.state != FC_WAIT) led_off();
        if (race) continue;
        if ((car.state == FC_WAIT || car.state == FC_STOP) && !dumping && !diag &&
            now - detail_at >= 1500u) detail_pending = 1;
        if (dumping && bt_tx_idle() && (car.state == FC_WAIT || car.state == FC_STOP)) {
            dump_trace(); log_at = now;
        } else if (detail_pending && bt_tx_idle() && (car.state == FC_WAIT || car.state == FC_STOP)) {
            detail_pending = 0; bt_send_sensor_detail(); log_at = detail_at = now;
        } else if (now - log_at >= (car.state == FC_WAIT || car.state == FC_STOP ? 500u : 200u) && bt_tx_idle()) {
            log_at = now; telemetry(&in, max_dt); max_dt = 0;
        }
    }
}
