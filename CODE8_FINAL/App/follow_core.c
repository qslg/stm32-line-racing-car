#include "follow_core.h"
#include "sensor_math.h"
#include <string.h>

#define CENTER_BITS     0x18u
#define MID4_BITS       0x3Cu
#define ARM_LEFT        1u
#define ARM_RIGHT       2u

static int16_t clamp16(int32_t value, int16_t low, int16_t high)
{
    if (value < low) return low;
    if (value > high) return high;
    return (int16_t)value;
}

static int32_t abs32(int32_t value)
{
    return value < 0 ? -value : value;
}

/* 8位传感器掩码左右翻转（用于 B 赛道左右镜像） */
static uint8_t reverse_bits8(uint8_t m)
{
    uint8_t i, out = 0;
    for (i = 0; i < 8u; ++i) {
        if (m & (uint8_t)(1u << i)) out |= (uint8_t)(0x80u >> i);
    }
    return out;
}

/* 将原始传感器输入转换为视角一致的虚拟输入（mirror=1 时左右物理量完全对称翻转） */
static void make_virtual_input(const follow_t *c, const follow_input_t *raw, follow_input_t *virt)
{
    *virt = *raw;
    if (c->mirror) {
        virt->mask = reverse_bits8(raw->mask);
        virt->position = (int16_t)-raw->position;
        virt->yaw10 = -raw->yaw10;
        virt->gz_dps10 = (int16_t)-raw->gz_dps10;
        if (raw->right_channel == 8u) virt->right_channel = 1u;
        else if (raw->right_channel == 1u) virt->right_channel = 8u;
    }
}

static void enter_state(follow_t *c, fc_state_t next, uint32_t now)
{
    if (next == FC_LINE) {
        /* 旋转和过缺口期间的全蓝不占用新一段的丢线时间。 */
        c->last_white_at = now;
        c->reacquiring = (uint8_t)(c->state == FC_SETTLE || c->state == FC_JUMP);
        c->edge_dir = 0;
    }
    c->state = next;
    c->entered = now;
    c->narrow_hits = 0;
    c->fast_hits = 0;
    c->fast_extra = 0;
    c->grid_armed = 0;
    c->evt_hits = 0;
    c->lost_hits = 0;
    c->was_lost = 0;
}

static void brake_motors(follow_t *c)
{
    c->left = MOTOR_BRAKE_PWM;
    c->right = MOTOR_BRAKE_PWM;
}

static void reset_pd(follow_t *c, int16_t position)
{
    uint8_t i;
    c->filtered = position;
    c->hist_i = 0;
    for (i = 0; i < 6u; ++i) c->history[i] = position;
}

static int16_t slew_pwm(int16_t old, int16_t target)
{
    if (old == MOTOR_BRAKE_PWM) old = 0;
    else if (old < LINE_MIN_PWM) old = LINE_MIN_PWM;
    target = clamp16(target, LINE_MIN_PWM, LINE_MAX_PWM);
    return clamp16(target, (int16_t)(old - PWM_SLEW_PER_TICK),
                           (int16_t)(old + PWM_SLEW_PER_TICK));
}

/* 连续切弯、边缘收线的差速斜率限制 */
static int16_t slew_arc_pwm(int16_t old, int16_t target)
{
    if (old == MOTOR_BRAKE_PWM) old = 0;
    else if (old < LINE_MIN_PWM) old = LINE_MIN_PWM;
    target = clamp16(target, LINE_MIN_PWM, LINE_MAX_PWM);
    return clamp16(target, (int16_t)(old - ARC_SLEW_PER_TICK),
                           (int16_t)(old + ARC_SLEW_PER_TICK));
}

/* 抗平行虚线干扰：出现多个白线团时，只跟踪距离上一帧位置最近的那一团 */
static uint8_t pick_anti_dashed_mask(uint8_t mask, int16_t prev_pos)
{
    uint8_t i = 0;
    uint8_t best_mask = mask;
    int32_t best_diff = 10000;

    while (i < 8u) {
        uint8_t cluster = 0;
        while (i < 8u && !(mask & (uint8_t)(1u << i))) ++i;
        while (i < 8u && (mask & (uint8_t)(1u << i))) {
            cluster |= (uint8_t)(1u << i);
            ++i;
        }
        if (cluster) {
            int16_t pos = sensor_math_mask_position(cluster);
            int32_t diff = abs32((int32_t)pos - (int32_t)prev_pos);
            if (diff < best_diff) {
                best_diff = diff;
                best_mask = cluster;
            }
        }
    }
    return best_mask;
}

/* 只在终点长直道或 EF 中段增加巡航目标。收速按实际里程，弯前余量从事件窗口下界算起。
 * 偏线时仍走原 PD 和限斜率。进入每个新动作时清除额外指令和稳线计数。 */
static void straight_boost(follow_t *c, const follow_input_t *in, const final_step_t *st,
                           int32_t mm, uint8_t clear_line)
{
    int32_t start, end, extra;
    uint8_t sprint = (uint8_t)(st->act == FA_SPRINT_FINISH);
    start = sprint ? FAST_SPRINT_IN_MM : FAST_STRAIGHT_IN_MM;
    end = sprint ? FAST_SPRINT_OUT_MM : (int32_t)st->min_mm - FAST_BEFORE_EVENT_MM;
    if (c->fast_mode > FAST_FULL || c->grid_test_mm || c->arc_en ||
        c->sprint_pwm != SPRINT_PWM || (!sprint && c->fast_mode != FAST_FULL) ||
        !clear_line || c->reacquiring || c->was_lost || !in->gyro_ok ||
        abs32(in->gz_dps10) > 220 || abs32(in->position) > 20 ||
        abs32(c->filtered) > 20 || mm >= end) {
        c->fast_hits = 0;
        c->fast_extra = 0;
        return;
    }
    if (c->fast_hits < FAST_STABLE_TICKS) ++c->fast_hits;
    if (c->fast_hits < FAST_STABLE_TICKS || mm < start) {
        c->fast_extra = 0;
        return;
    }
    extra = sprint ? FAST_SPRINT_PWM - SPRINT_PWM : FAST_GRID_IN_PWM - APPROACH_PWM;
    if (end - mm < FAST_RAMP_DOWN_MM) extra = extra * (end - mm) / FAST_RAMP_DOWN_MM;
    c->fast_extra = clamp16(extra, 0, (int16_t)(c->fast_extra + FAST_RISE_PER_TICK));
}

/* 通用 ML 可调循迹控制器（PD + 急弯非线性平方项 + MPU6050角速度阻尼） */
static void run_line_pid(follow_t *c, int16_t position, int16_t gz_dps10, int16_t cruise_base)
{
    int16_t p, old, base_out;
    int32_t lin, nonlin, gz_damp, corr;

    c->filtered = (int16_t)((c->filtered + position) / 2);
    p = c->filtered;
    if (abs32(p) <= LINE_DEADBAND) p = 0;

    old = c->history[c->hist_i];
    c->history[c->hist_i] = p;
    c->hist_i = (uint8_t)((c->hist_i + 1u) % 6u);

    lin = ((int32_t)p * c->line_kp + (int32_t)(p - old) * c->line_kd) / 70;
    nonlin = ((int32_t)p * abs32(p) * c->line_knl) / 4900;
    gz_damp = (c->line_kgz > 0 && c->yaw_sign)
            ? clamp16(-((int32_t)gz_dps10 * c->yaw_sign * c->line_kgz) / 200, -90, 90)
            : 0;
    corr = clamp16(lin + nonlin + gz_damp, -LINE_TURN_LIMIT, LINE_TURN_LIMIT);

    base_out = (int16_t)(cruise_base - abs32(p) * (cruise_base - 260) / 70);
    if (base_out < 260) base_out = 260;
    c->left = slew_pwm(c->left, (int16_t)(base_out + corr));
    c->right = slew_pwm(c->right, (int16_t)(base_out - corr));
}

static void hold_yaw(follow_t *c, const follow_input_t *in, int16_t pwm, int32_t target10)
{
    int16_t corr = 0;
    if (in->gyro_ok && c->yaw_sign) {
        int32_t err = (target10 - in->yaw10) * c->yaw_sign;
        int32_t damp = -((int32_t)in->gz_dps10 * c->yaw_sign) / 14;
        corr = clamp16((err * 4) / 5 + damp, -90, 90);
    }
    c->left = clamp16((int32_t)pwm + corr, ROLL_MIN_PWM, LINE_MAX_PWM);
    c->right = clamp16((int32_t)pwm - corr, ROLL_MIN_PWM, LINE_MAX_PWM);
}

static void straight_gyro(follow_t *c, const follow_input_t *in, int16_t pwm)
{
    hold_yaw(c, in, pwm, c->line_yaw);
}

/* 弯道甩出探头后顺着丢线方向继续大差速追线，居中短时丢线则陀螺仪直行保持 */
static void recover_lost_line(follow_t *c, const follow_input_t *in, int16_t straight_pwm)
{
    if (abs32(c->filtered) >= 22) {
        int16_t dir = (c->filtered > 0) ? 1 : -1;
        c->left = slew_pwm(c->left, (int16_t)(220 + dir * 180));
        c->right = slew_pwm(c->right, (int16_t)(220 - dir * 180));
    } else {
        straight_gyro(c, in, straight_pwm);
    }
}

static int32_t turn_progress(const follow_t *c, int32_t yaw10)
{
    if (c->yaw_sign && c->turn_dir) {
        return (yaw10 - c->turn_yaw10) * c->yaw_sign * c->turn_dir;
    }
    return abs32(yaw10 - c->turn_yaw10);
}

/* 只预测沿当前指令方向的余转，单位 0.1°。禁止用反向角速度提前结束。 */
static int32_t brake_lead(int32_t rate10, int32_t lead_ms)
{
    return clamp16(rate10 * lead_ms / 1000, 0, 260);
}

static const final_step_t *current_step(const follow_t *c)
{
    if (c->grid_test_mm) return grid_test_get(c->grid_plan, c->step_idx);
    return final_course_get(c->shortcut_en, c->grid_plan, c->step_idx, c->mirror);
}

static int16_t push_speed(const follow_t *c, const final_step_t *st)
{
    if (st && (st->flags & FF_CREEP)) return 260;
    return (st && (st->flags & FF_SLOW)) ? APPROACH_PWM : c->base;
}

/* 从当前 step_idx 加载并启动对应的动作状态 */
static void launch_current_step(follow_t *c, const follow_input_t *in)
{
    const final_step_t *st = current_step(c);
    if (!st) {
        follow_stop(c, WHY_FINISH_LINE, in->now);
        return;
    }
    c->step_start_mm = in->dist_mm;
    c->hex_cut_mm = 0;
    if (st->flags & FF_HEX_OUTER) c->hex_white_mm = in->dist_mm;
    if (st->flags & FF_HEX_TOP_TURN) {
        c->hex_top_valid = in->gyro_ok;
        c->hex_top_yaw10 = in->yaw10;
    }
    if (st->flags & FF_OPENING) {
        /* 虚拟 A 道右转时 yaw 递减。镜像已经由 make_virtual_input 处理。 */
        c->line_yaw = c->start_yaw10 + (int32_t)st->arg * c->yaw_sign;
    }
    switch (st->act) {
    case FA_LINE_EVT:
        reset_pd(c, in->position);
        enter_state(c, FC_LINE, in->now);
        if (st->flags & FF_OPENING) c->reacquiring = 0;
        break;
    case FA_STRAIGHT_PUSH:
        enter_state(c, FC_PUSH, in->now);
        straight_gyro(c, in, c->step_idx == 0u ? 240 :
                      (st->flags & FF_CREEP) ? 260 : APPROACH_PWM);
        break;
    case FA_BLIND_JUMP:
        if (abs32(in->yaw10 - c->line_yaw) > 50) {
            follow_stop(c, WHY_TURN_ANGLE, in->now);
            break;
        }
        enter_state(c, FC_JUMP, in->now);
        straight_gyro(c, in, c->base);
        break;
    case FA_TURN_ANGLE:
        c->turn_dir = st->arg >= 0 ? 1 : -1;
        c->turn_target10 = (int16_t)abs32(st->arg);
        c->departure_hits = 0;
        c->settle_nudge = 0;
        c->turn_arc = (uint8_t)(!(st->flags & FF_OPENING) && c->arc_en &&
                                c->turn_target10 <= ARC_TURN_MAX_DEG10);
        if (c->turn_arc) {
            /* 备选连续切弯 */
            c->turn_gyro = in->gyro_ok;
            c->turn_yaw10 = in->yaw10;
            enter_state(c, FC_PIVOT, in->now);
        } else {
            brake_motors(c);
            enter_state(c, FC_CORNER_WAIT, in->now);
        }
        break;
    case FA_SPRINT_FINISH:
        reset_pd(c, in->position);
        enter_state(c, FC_LINE, in->now);
        break;
    default:
        follow_stop(c, WHY_USER, in->now);
        break;
    }
}

static void advance_step(follow_t *c, const follow_input_t *in)
{
    ++c->step_idx;
    if (c->step_idx >= c->total_steps) {
        follow_stop(c, WHY_FINISH_LINE, in->now);
        return;
    }
    launch_current_step(c, in);
}

/* 起点的两个短引线。折边和岔口都只认预期一侧的形状，不用全蓝或里程代替。
 * 直道窄线仅微调，进入折边或碰到支线时锁航向，避免先追线再叠加定角转向。 */
static void opening_line(follow_t *c, const follow_input_t *in, const final_step_t *st,
                         uint8_t narrow, uint8_t arms, uint8_t n)
{
    uint8_t first = (uint8_t)((st->ev_mask & FEV_RIGHT_EDGE) != 0u);
    int32_t mm = in->dist_mm - (first ? c->start_mm : c->step_start_mm);
    uint8_t hit = first ? (narrow && in->position >= 40)
                        : ((arms & ARM_RIGHT) && n >= 3u);
    int16_t trim = 0;
    if (mm >= st->max_mm || in->now - c->entered >= 2500u ||
        (!n && in->now - c->last_white_at >= GAP_HOLD_MS)) {
        follow_stop(c, first ? WHY_PRE_EDGE : WHY_FORK, in->now);
        return;
    }
    if (mm >= st->min_mm && hit) {
        if (++c->evt_hits >= 2u) {
            if (!first) c->fork_mm = in->dist_mm;
            advance_step(c, in);
            return;
        }
    } else {
        c->evt_hits = 0;
    }
    if (narrow && !arms && !hit && abs32(in->position) <= 30 &&
        !(first && mm >= st->min_mm && in->position >= 20)) {
        trim = (int16_t)(in->position / 2);
    }
    straight_gyro(c, in, first ? APPROACH_PWM : 310);
    c->left += trim;
    c->right -= trim;
}

/* 单侧边缘短暂消失时仍按原方向收回。差速指令经过斜率限制和速度 PI。 */
static void pull_toward_line(follow_t *c, int16_t dir, int16_t outer, int16_t inner)
{
    c->left  = slew_arc_pwm(c->left,  dir > 0 ? outer : inner);
    c->right = slew_arc_pwm(c->right, dir > 0 ? inner : outer);
}

/* 只在宿舍模式记忆最近一次单侧压线。宽线退出前最后一帧的重心常会回跳。 */
static void free_track(follow_t *c, const follow_input_t *in, uint8_t n,
                       uint8_t clusters, uint8_t arms)
{
    if (n) {
        if (clusters == 1u && (abs32(in->position) >= 50 ||
            (n >= 4u && (arms == ARM_LEFT || arms == ARM_RIGHT)))) {
            c->edge_dir = in->position > 0 ? 1 : -1;
            c->edge_at = in->now;
            reset_pd(c, in->position);
            pull_toward_line(c, c->edge_dir, 340, -120);
        } else {
            if (c->was_lost || (c->edge_dir && in->now - c->edge_at <= 80u)) {
                reset_pd(c, in->position);
                if (c->left < 0 || c->right < 0) {
                    pull_toward_line(c, 1, 240, 240);
                    c->was_lost = 0;
                    return;
                }
            }
            run_line_pid(c, in->position, in->gz_dps10, c->base);
        }
        c->was_lost = 0;
    } else {
        c->was_lost = 1;
        if (in->now - c->last_white_at >= GAP_HOLD_MS) {
            follow_stop(c, WHY_NO_LINE, in->now);
            return;
        }
        if (c->edge_dir && c->last_white_at - c->edge_at <= 80u) {
            pull_toward_line(c, c->edge_dir, 380, -180);
        } else {
            recover_lost_line(c, in, APPROACH_PWM);
        }
    }
}

/* 停转或过缺口后低速接线。 */
static uint8_t reacquire_line(follow_t *c, const follow_input_t *in,
                              const final_step_t *st, int32_t moved_mm, uint8_t narrow)
{
    if (in->gyro_ok && abs32(in->yaw10 - c->line_yaw) > 250) {
        follow_stop(c, WHY_TURN_ANGLE, in->now);
        return 1;
    }
    /* O 点转弯后可能平行偏在终点线外。只在首次接线时允许低速内收，
     * 不累计叠加角度。已经压到边灯就交给下方的双向追线。 */
    if (st->act == FA_SPRINT_FINISH) {
        if (!in->gyro_ok || moved_mm >= SPRINT_SEEK_MAX_MM ||
            in->now - c->entered >= SPRINT_SEEK_MAX_MS) {
            follow_stop(c, WHY_NO_LINE, in->now);
            return 1;
        }
        if (!in->mask && moved_mm >= SPRINT_SEEK_START_MM &&
            in->now - c->last_white_at > 80u) {
            int32_t offset = c->sprint_short ? -SPRINT_SEEK_DEG10 : SPRINT_SEEK_DEG10;
            hold_yaw(c, in, 270, c->line_yaw + c->yaw_sign * offset);
            return 1;
        }
    }
    /* 快速扫过中线时继续减速，避免误认为已经稳定。 */
    if (c->narrow_hits >= 2u && (!in->gyro_ok || abs32(in->gz_dps10) <= 450)) {
        c->reacquiring = 0;
        reset_pd(c, in->position);
        return 0;
    }
    if (st->flags & FF_GRID) {
        /* 349 S15 在 650 ms 仍有边线。仅将稳定的单团交回 PD，不用宽线解锁。 */
        if (narrow && in->now - c->entered >= 450u &&
            abs32(in->gz_dps10) <= 650) {
            c->reacquiring = 0;
            reset_pd(c, in->position);
            return 0;
        }
        if (in->now - c->last_white_at >= 450u || in->now - c->entered >= 850u ||
            moved_mm >= SENSOR_TO_PIVOT_MM) {
            follow_stop(c, WHY_NO_LINE, in->now);
            return 1;
        }
        if (sensor_math_count(in->mask) >= 5u) {
            straight_gyro(c, in, 240);
            return 1;
        }
    } else if (st->act != FA_SPRINT_FINISH &&
               (in->now - c->entered >= GAP_HOLD_MS || moved_mm >= SENSOR_TO_PIVOT_MM)) {
        follow_stop(c, WHY_NO_LINE, in->now);
        return 1;
    }
    if (narrow) {
        c->filtered = in->position;
    } else if (in->mask || in->now - c->last_white_at > 80u) {
        c->filtered = 0;
    }
    if (abs32(c->filtered) >= 30) {
        int16_t dir = c->filtered > 0 ? 1 : -1;
        int32_t rate = (int32_t)in->gz_dps10 * c->yaw_sign * dir;
        /* 已在快速向线转动时收掉反拉，给惯性留余量。 */
        if (in->gyro_ok && rate > 650) pull_toward_line(c, dir, 240, 200);
        else if (st->flags & FF_GRID) pull_toward_line(c, dir, 290, abs32(c->filtered) >= 50 ? -40 : 80);
        else pull_toward_line(c, dir, 310, abs32(c->filtered) >= 50 ? -120 : 60);
    } else {
        straight_gyro(c, in, 240);
    }
    return 1;
}

void follow_init(follow_t *c, uint32_t now)
{
    memset(c, 0, sizeof(*c));
    c->base = FOLLOW_PWM;
    c->sprint_pwm = SPRINT_PWM;
    c->pivot_pwm = PIVOT_PWM;
    c->advance_ms = CORNER_ADVANCE_MS;
    c->line_kp = LINE_KP;
    c->line_kd = LINE_KD;
    c->line_knl = LINE_KNL;
    c->line_kgz = LINE_KGZ;
    c->shortcut_en = 1;
    c->grid_plan = 0;
    c->mirror = 0;
    c->free_follow = 0;
    c->arc_en = 0;
    c->last_tick = now;
    enter_state(c, FC_WAIT, now);
}

/* 决赛放宽起跑条件：车头停在蓝底起点框内未压白线也允许直接起跑 */
uint8_t follow_start_shape(uint8_t calibrated, uint8_t right_channel)
{
    return (uint8_t)(calibrated == 8u && (right_channel == 1u || right_channel == 8u));
}

void follow_stop(follow_t *c, fc_reason_t why, uint32_t now)
{
    c->why = why;
    c->left = 0;
    c->right = 0;
    enter_state(c, FC_STOP, now);
}

static uint8_t start_run(follow_t *c, const follow_input_t *raw_in, uint16_t test_mm)
{
    follow_input_t in;
    make_virtual_input(c, raw_in, &in);
    if (!follow_start_shape(in.calibrated, in.right_channel)) {
        c->why = WHY_CAL;
        return 0;
    }
    if (!c->free_follow && !in.gyro_ok) {
        c->why = WHY_OPEN_IMU;
        return 0;
    }
    c->yaw_sign = -1;
    c->start_yaw10 = c->line_yaw = in.yaw10;
    c->start_mm = c->fork_mm = in.dist_mm;
    c->hex_top_valid = 0;
    c->sprint_short = 0;
    c->hex_cut_mm = 0;
    c->why = WHY_NONE;
    c->turns = 0;
    c->left = c->right = 0;
    c->last_tick = c->started_at = c->last_white_at = c->progress_at = in.now;
    c->step_idx = 0;
    c->grid_test_mm = test_mm;
    c->total_steps = test_mm ? grid_test_total(c->grid_plan) :
        (c->free_follow ? 0u : final_course_total(c->shortcut_en, c->grid_plan));

    if (c->free_follow) {
        reset_pd(c, in.position);
        enter_state(c, FC_LINE, in.now);
    } else {
        launch_current_step(c, &in);
    }
    return 1;
}

uint8_t follow_start(follow_t *c, const follow_input_t *in)
{
    return start_run(c, in, 0);
}

uint8_t follow_grid_start(follow_t *c, const follow_input_t *in, uint16_t push_mm)
{
    if (c->state != FC_WAIT && c->state != FC_STOP) return 0;
    if (!in->gyro_ok) { c->why = WHY_GRID_IMU; return 0; }
    if (push_mm < 90u || push_mm > 140u || c->free_follow || c->arc_en ||
        !(in->mask & CENTER_BITS) || sensor_math_clusters(in->mask) != 1u ||
        sensor_math_count(in->mask) > 4u || abs32(in->position) > 20) {
        c->why = WHY_GRID_ENTRY;
        return 0;
    }
    return start_run(c, in, push_mm);
}

void follow_step(follow_t *c, const follow_input_t *raw_in)
{
    follow_input_t in;
    uint32_t now, dt, elapsed;
    uint8_t mask, n, clusters, narrow, centered, arms = 0, feature, dashed = 0, grid_wide;
    int32_t moved_mm;
    const final_step_t *st;

    make_virtual_input(c, raw_in, &in);
    now = in.now;
    dt = now - c->last_tick;
    elapsed = now - c->entered;
    c->last_tick = now;

    if (c->state == FC_WAIT || c->state == FC_STOP) return;
    if (in.calibrated != 8u) { follow_stop(c, WHY_CAL, now); return; }
    if (dt > CONTROL_MAX_DT_MS) { follow_stop(c, WHY_TIMING, now); return; }
    if (now - c->started_at >= FOLLOW_RUN_MAX_MS) { follow_stop(c, WHY_RUN_TIMEOUT, now); return; }

    st = c->free_follow ? NULL : current_step(c);
    mask = in.mask;
    n = sensor_math_count(mask);
    clusters = sensor_math_clusters(mask);
    /* 两条平行线各亮 3 路时也是分离的两团。保留 4+2 等有宽臂的候选。 */
    if (st && (st->flags & FF_ANTI_DASHED) && clusters >= 2u &&
        (n <= 5u || (n == 6u && clusters == 2u &&
                     !(mask & (mask >> 1) & (mask >> 2) & (mask >> 3))))) {
        in.mask = mask = pick_anti_dashed_mask(mask, c->reacquiring ? 0 : c->filtered);
        in.position = sensor_math_mask_position(mask);
        n = sensor_math_count(mask);
        clusters = 1u;
        dashed = 1u;
    }
    narrow = (uint8_t)(clusters == 1u && n >= 1u && n <= 4u);
    centered = (uint8_t)(narrow && (mask & MID4_BITS) && abs32(in.position) <= 28);
    if (n) c->last_white_at = now;

    if (clusters == 1u && n >= 3u && (mask & MID4_BITS)) {
        if (mask & 0xC0u) arms |= ARM_LEFT;
        if (mask & 0x03u) arms |= ARM_RIGHT;
    } else if (clusters >= 2u && (mask & CENTER_BITS)) {
        if (mask & 0xC0u) arms |= ARM_LEFT;
        if (mask & 0x03u) arms |= ARM_RIGHT;
    }
    feature = (uint8_t)(!dashed && (arms != 0u || n >= 5u));
    /* 图 4 的搜索区间较宽。只有边缘压线或偏移的三灯窄线不能当成分岔。 */
    if (st && (st->ev_mask & FEV_BRANCH)) {
        feature = (uint8_t)((mask & CENTER_BITS) && arms && (n >= 4u || clusters >= 2u));
    }
    if (st && (st->flags & FF_HEX_X)) {
        /* X 有两团分开的斜臂，也会整片扫过中间四灯。单侧三灯不算。 */
        feature = (uint8_t)(n >= 4u || (clusters >= 2u &&
                  (((mask & 0xC0u) && (mask & 0x0Fu)) ||
                   ((mask & 0x03u) && (mask & 0xF0u)))));
    } else if (st && (st->flags & FF_HEX_OUTER)) {
        if (n) c->hex_white_mm = in.dist_mm;
        feature = (uint8_t)(feature && n >= 4u);
    }
    grid_wide = (uint8_t)(st && (st->flags & FF_GRID) && feature);
    moved_mm = in.dist_mm - c->step_start_mm;
    if (st && (st->flags & FF_OPENING)) {
        if (!in.gyro_ok) { follow_stop(c, WHY_OPEN_IMU, now); return; }
        if (st->act != FA_TURN_ANGLE && abs32(in.yaw10 - c->line_yaw) > 120) {
            follow_stop(c, WHY_TURN_ANGLE, now);
            return;
        }
        if (c->state == FC_PUSH && elapsed >= 1400u) {
            follow_stop(c, WHY_STEP_TIMEOUT, now);
            return;
        }
    }
    /* 若轴心还差几厘米到 O，右转后半程探头会先从直道上扫过。
     * 连续居中才改变全蓝时的默认搜索方向，绝不据此提前结束旋转。 */
    if (st && (st->flags & FF_HEX_FINAL_TURN) && c->turn_gyro && in.gyro_ok &&
        (c->state == FC_PIVOT || c->state == FC_SETTLE)) {
        int32_t remain = c->turn_target10 - turn_progress(c, in.yaw10);
        if (remain >= 100 && remain <= 400 && centered && !feature) {
            if (++c->evt_hits >= 2u) c->sprint_short = 1u;
        } else {
            c->evt_hits = 0;
        }
    }
    if (st && (st->flags & FF_SHORT_EXIT) &&
        (!in.gyro_ok || abs32(in.yaw10 - c->line_yaw) > 120)) {
        follow_stop(c, WHY_TURN_ANGLE, now);
        return;
    }
    if (c->grid_test_mm || (st && (st->flags & (FF_GRID | FF_GRID_ENTRY)))) {
        if (!in.gyro_ok) { follow_stop(c, WHY_GRID_IMU, now); return; }
        /* 全程到入口有 1.50 m 直道，不能套用单测 60 cm 的时间上限。 */
        if (!st || elapsed >= ((st->flags & FF_GRID_ENTRY) && !c->grid_test_mm ? 6500u : 3500u) ||
            (c->state == FC_PUSH && elapsed >= 1400u)) {
            follow_stop(c, WHY_STEP_TIMEOUT, now);
            return;
        }
        if (c->state == FC_LINE && (st->flags & FF_GRID_ENTRY)) {
            /* 菱形入口可能是左右两臂，中间无白线。不能靠走满距离猜测入口。 */
            if (clusters == 2u && (mask & 0xF0u) && (mask & 0x0Fu)) feature = 1u;
            if (moved_mm >= st->max_mm ||
                (!n && now - c->last_white_at >= (c->grid_test_mm ? 100u : GAP_HOLD_MS))) {
                follow_stop(c, WHY_GRID_ENTRY, now);
                return;
            }
        }
        if (c->state == FC_LINE && (st->flags & FF_GRID)) {
            /* 只允许已开始的两帧确认在上限处完成，过界不再借下一路口。 */
            if (moved_mm > st->max_mm || (moved_mm == st->max_mm && !c->evt_hits)) { follow_stop(c, WHY_STEP_TIMEOUT, now); return; }
            if (!n && now - c->last_white_at >= GAP_HOLD_MS) {
                follow_stop(c, WHY_NO_LINE, now);
                return;
            }
        }
    }

    switch (c->state) {
    case FC_LINE:
        if (st && (st->flags & FF_OPENING)) {
            opening_line(c, &in, st, narrow, arms, n);
            break;
        }
        if (centered && !feature) {
            c->progress_at = now;
            if (++c->narrow_hits >= 10u) {
                c->narrow_hits = 10u;
                if (!c->reacquiring) c->line_yaw = in.yaw10;
            }
        } else {
            c->narrow_hits = 0;
        }

        if (c->free_follow) {
            free_track(c, &in, n, clusters, arms);
            break;
        }

        if (!st) { follow_stop(c, WHY_FINISH_LINE, now); break; }
        if (c->grid_test_mm && c->step_idx + 1u == c->total_steps) {
            /* 最后一转后沿出口线低速行驶，探头距轴心约 137 mm，避免驶到下一弯。 */
            if (moved_mm >= st->min_mm) {
                if (c->reacquiring || !centered || feature) {
                    follow_stop(c, WHY_NO_LINE, now);
                } else {
                    brake_motors(c);
                    enter_state(c, FC_FINISH_OVER, now);
                }
            } else if (!c->reacquiring || !reacquire_line(c, &in, st, moved_mm, narrow)) {
                if (n) run_line_pid(c, in.position, in.gz_dps10, 260);
                else straight_gyro(c, &in, 240);
            }
            break;
        }
        if (c->reacquiring && reacquire_line(c, &in, st, moved_mm, narrow)) break;
        if (st->flags & FF_GRID) {
            /* 离开旧口才解锁。锁存到本段结束，短暂全蓝不算路口。
             * 候选的第一帧锁航向，不让循线 PD 把车头带向支线。 */
            if (c->narrow_hits >= 2u) c->grid_armed = 1u;
            if (!c->grid_armed) feature = 0u;
        }
        if (st->flags & FF_AFTER_JUMP) {
            /* 接线搜索从实际落地处量，交叉点窗口则从岔口量，避免晚接线错过三角。 */
            moved_mm = in.dist_mm - c->fork_mm;
            if (moved_mm >= st->max_mm || elapsed >= LAND_TO_X_TIMEOUT_MS ||
                (!n && now - c->last_white_at >= 250u)) {
                follow_stop(c, WHY_CROSS, now);
                break;
            }
        }

        /* 斜边中段失线不能一直滑到窗口内再当成尖角，X 更不能靠全蓝触发。 */
        if (((st->flags & FF_HEX_OUTER) && !n && now - c->last_white_at >= 60u &&
             c->hex_white_mm - c->step_start_mm < (int32_t)st->min_mm - HEX_LOSS_CUT_MAX_MM) ||
            ((st->flags & FF_HEX_X) && !n && now - c->last_white_at >= 200u)) {
            follow_stop(c, WHY_NO_LINE, now);
            break;
        }

        /* 1. 速度与循迹输出 */
        if (c->fast_mode && (st->act == FA_SPRINT_FINISH || (st->flags & FF_FAST_MID))) {
            straight_boost(c, &in, st, moved_mm,
                           (uint8_t)(centered && !feature && !dashed && n <= 3u));
        }
        if (st->act == FA_SPRINT_FINISH) {
            if (!n && moved_mm < st->min_mm && now - c->last_white_at >= SPRINT_LOST_MS) {
                follow_stop(c, WHY_NO_LINE, now);
                break;
            }
            if (n) run_line_pid(c, in.position, in.gz_dps10, (int16_t)(c->sprint_pwm + c->fast_extra));
            else straight_gyro(c, &in, c->sprint_pwm);
        } else if ((st->flags & (FF_HEX_X | FF_HEX_OUTER)) && moved_mm >= st->min_mm && feature) {
            /* 不用横臂重心打方向。让对齐直推沿看见路口时的车头方向进行。 */
            if (!c->evt_hits && in.gyro_ok) c->line_yaw = in.yaw10;
            straight_gyro(c, &in, APPROACH_PWM);
        } else if ((st->flags & FF_HEX_OUTER) && moved_mm >= st->min_mm && !n) {
            /* 等待全蓝确认时不要大差速追最后一个边灯。 */
            if (!c->was_lost && in.gyro_ok) c->line_yaw = in.yaw10;
            c->was_lost = 1;
            straight_gyro(c, &in, APPROACH_PWM);
        } else if (grid_wide || ((st->ev_mask & FEV_BRANCH) && feature)) {
            straight_gyro(c, &in, APPROACH_PWM);
        } else if (n) {
            int16_t cruise = (st->flags & FF_SLOW) ? APPROACH_PWM : c->base;
            if (c->was_lost) {
                reset_pd(c, in.position);
                c->was_lost = 0;
            }
            run_line_pid(c, in.position, in.gz_dps10, (int16_t)(cruise + c->fast_extra));
        } else {
            c->was_lost = 1;
            recover_lost_line(c, &in, APPROACH_PWM);
        }

        /* 2. 终点冲刺线检测（里程达标后压到横线或全蓝越线即过线延迟刹停） */
        if (st->act == FA_SPRINT_FINISH) {
            if (moved_mm >= (int32_t)st->min_mm && (n >= 5u || !n)) {
                if (++c->evt_hits >= 2u) {
                    enter_state(c, FC_FINISH_OVER, now);
                }
            } else {
                c->evt_hits = 0;
            }
            if (st->max_mm && moved_mm >= (int32_t)st->max_mm) {
                enter_state(c, FC_FINISH_OVER, now);
            }
            break;
        }

        /* 允许在上限处收齐第二帧，超过上限的帧不能补判。 */
        if (st->max_mm && moved_mm > (int32_t)st->max_mm) {
            follow_stop(c, WHY_STEP_TIMEOUT, now);
            break;
        }

        /* 3. 常规事件检测（仅在走满最小防误触里程 min_mm 后激活，且屏蔽干扰虚线） */
        if (moved_mm >= (int32_t)st->min_mm) {
            uint8_t hit = 0;
            if (st->ev_mask & FEV_DIST_ONLY) hit = 1u;
            if ((st->ev_mask & (FEV_ANY_FEATURE | FEV_BRANCH)) && feature) {
                hit = 1u;
            }
            if ((st->ev_mask & FEV_LEFT_ARM) && (arms & ARM_LEFT)) hit = 1u;
            if ((st->ev_mask & FEV_RIGHT_ARM) && (arms & ARM_RIGHT)) hit = 1u;

            if (hit) {
                if (++c->evt_hits >= 2u) {
                    advance_step(c, &in);
                    break;
                }
            } else {
                c->evt_hits = 0;
            }

            if ((st->ev_mask & FEV_LOST_LINE) && !n && now - c->last_white_at >= 45u) {
                if (++c->lost_hits >= 2u) {
                    advance_step(c, &in);
                    /* launch_current_step 清零补偿，随后只写入本次外角对齐。 */
                    if ((st->flags & FF_HEX_OUTER) && c->state == FC_PUSH) {
                        c->hex_cut_mm = (uint8_t)clamp16(in.dist_mm - c->hex_white_mm,
                                                         0, HEX_LOSS_CUT_MAX_MM);
                    }
                    break;
                }
            } else {
                c->lost_hits = 0;
            }
        } else if (!n && now - c->last_white_at >= GAP_HOLD_MS) {
            follow_stop(c, WHY_NO_LINE, now);
            break;
        }

        if (st->max_mm && moved_mm >= (int32_t)st->max_mm) {
            /* 未见事件不能仅凭里程转弯，保留原步骤供蓝牙定位。 */
            follow_stop(c, WHY_STEP_TIMEOUT, now);
        }
        break;

    case FC_PUSH:
        {
            int16_t push_pwm = push_speed(c, st);
            if (elapsed >= 1400u || (st && st->max_mm && moved_mm > st->max_mm + 15)) {
                follow_stop(c, WHY_STEP_TIMEOUT, now);
                break;
            }
            if (c->step_idx == 0u && elapsed < 120u && push_pwm > 240) {
                push_pwm = (int16_t)(240 + ((int32_t)(push_pwm - 240) * (int32_t)elapsed) / 120);
            }
            straight_gyro(c, &in, push_pwm);
        }
        if (!st || moved_mm + c->hex_cut_mm >= (int32_t)(c->grid_test_mm && (st->flags & FF_GRID_ALIGN) ?
                                         c->grid_test_mm : st->min_mm)) {
            /* 出框直推：跨越顶边框后需稳稳抓到窄白线再切入循线（兜底 max_mm） */
            if (st && c->step_idx == 0u && !(narrow && abs32(in.position) <= 40) &&
                moved_mm < (int32_t)st->max_mm && elapsed < 1400u) {
                break;
            }
            c->progress_at = now;
            advance_step(c, &in);
        }
        break;

    case FC_JUMP:
        /* 从近端支线开始算 60 cm，不能把 FORK_ALIGN 的 70 mm 重复加进去。
         * 落地点允许边探头接线，未确认窄线绝不因为超时/走够距离而假装成功。 */
        moved_mm = in.dist_mm - c->fork_mm;
        if (!st || moved_mm >= st->max_mm || elapsed >= 2200u) {
            follow_stop(c, WHY_LANDING, now);
            break;
        }
        straight_gyro(c, &in, c->base);
        if (moved_mm >= st->min_mm && narrow && n <= 3u) {
            if (!c->narrow_hits) c->landing_first_mm = in.dist_mm;
            if (c->narrow_hits < JUMP_LAND_HITS) ++c->narrow_hits;
            if (c->narrow_hits >= JUMP_LAND_HITS &&
                in.dist_mm - c->landing_first_mm >= JUMP_VERIFY_MM) {
                c->progress_at = now;
                advance_step(c, &in);
            }
        } else {
            c->narrow_hits = 0;
        }
        break;

    case FC_CORNER_WAIT:
        if (elapsed < TURN_BRAKE_MS) brake_motors(c);
        else c->left = c->right = 0;

        if (elapsed >= CORNER_PAUSE_MS) {
            c->turn_gyro = in.gyro_ok;
            c->turn_yaw10 = in.yaw10;
            if (st && (st->flags & FF_HEX_NO_TURN) && c->hex_top_valid && in.gyro_ok) {
                /* N→O 垂直于顶边。仅有限修正出口左转，避免照搬某趟绝对 yaw。 */
                int32_t target = c->hex_top_yaw10 + 900 * c->yaw_sign;
                int32_t left = (in.yaw10 - target) * c->yaw_sign;
                c->turn_target10 = clamp16(left, 170, 310);
            }
            if (st && (st->flags & FF_OPENING)) {
                /* 刹停后只补剩余角，不再从已偏转的车头额外加 45°。 */
                int32_t delta = (c->line_yaw - in.yaw10) * c->yaw_sign;
                if (delta < -40 || delta > 650) {
                    follow_stop(c, WHY_TURN_ANGLE, now);
                    break;
                }
                c->turn_dir = delta < 0 ? -1 : 1;
                c->turn_target10 = (int16_t)abs32(delta);
                if (c->turn_target10 <= 40) {
                    enter_state(c, FC_SETTLE, now);
                    break;
                }
            }
            enter_state(c, FC_PIVOT, now);
        }
        break;

    case FC_PIVOT:
        if (c->turn_arc) {
            /* 2WD 全角度不停顿连续动态切弯：三档曲率 + 收尾减速 + 角速度前馈提前交接 */
            int32_t angle = turn_progress(c, in.yaw10);
            int32_t tgt = (int32_t)c->turn_target10;
            int32_t rate = abs32(in.gz_dps10);
            int32_t lead = clamp16(45 + rate / 16, 45, 165);
            int32_t cap_ang = tgt > 300 ? tgt - 200 : tgt / 2;
            int16_t outer, inner;
            uint8_t line_hit, angle_done;

            if (tgt < 600) {
                outer = ARC_OUTER_SOFT_PWM;
                inner = ARC_INNER_SOFT_PWM;
            } else if (tgt <= 950) {
                outer = ARC_OUTER_MID_PWM;
                inner = ARC_INNER_MID_PWM;
            } else {
                outer = ARC_OUTER_SHARP_PWM;
                inner = ARC_INNER_SHARP_PWM;
            }

            if (c->turn_gyro && !in.gyro_ok) c->turn_gyro = 0;
            if (c->turn_gyro && angle >= tgt - ARC_SLOW_ZONE_DEG10) {
                outer = ARC_SLOW_OUTER_PWM;
                if (inner < 40) inner = (int16_t)(inner / 2);
            }

            c->left = slew_arc_pwm(c->left, c->turn_dir > 0 ? outer : inner);
            c->right = slew_arc_pwm(c->right, c->turn_dir > 0 ? inner : outer);

            if (c->departure_hits < 2u) {
                c->departure_hits = centered ? 0u : (uint8_t)(c->departure_hits + 1u);
            }
            line_hit = (uint8_t)(elapsed >= PIVOT_MIN_MS && c->departure_hits >= 2u &&
                                 narrow && !feature && abs32(in.position) <= 32 &&
                                 (c->turn_gyro ? angle >= cap_ang : elapsed >= 220u));
            angle_done = (uint8_t)(c->turn_gyro && angle >= tgt - lead);

            if (line_hit || angle_done) {
                /* 直道基准航向取理想目标角，且重置对称初速消除内轮负值残留过冲 */
                c->line_yaw = c->turn_gyro
                            ? c->turn_yaw10 + tgt * c->turn_dir * c->yaw_sign
                            : in.yaw10;
                c->left = ARC_HANDOFF_PWM;
                c->right = ARC_HANDOFF_PWM;
                ++c->turns;
                c->progress_at = now;
                advance_step(c, &in);
                break;
            }
            if (c->turn_gyro && angle >= tgt + 320) {
                follow_stop(c, WHY_TURN_ANGLE, now);
                break;
            }
            if (elapsed >= PIVOT_TIMEOUT_MS) {
                follow_stop(c, WHY_TURN_TIMEOUT, now);
            }
            break;
        }
        {
            int16_t pwm = c->pivot_pwm;
            int16_t slow_pwm = (int16_t)(c->pivot_pwm - PIVOT_SLOW_DELTA);
            int32_t angle = turn_progress(c, in.yaw10);
            int32_t tgt = (int32_t)c->turn_target10;
            int32_t slow_ang = tgt > 350 ? tgt - 300 : tgt / 2;
            int32_t rate = (int32_t)in.gz_dps10 * c->yaw_sign * c->turn_dir;
            uint8_t opening = (uint8_t)(st && (st->flags & FF_OPENING));
            int32_t lead = brake_lead(rate, opening ? PRE_BRAKE_LEAD_MS : PIVOT_BRAKE_LEAD_MS);
            uint8_t line_hit;

            if (slow_pwm < PIVOT_SLOW_FLOOR) slow_pwm = PIVOT_SLOW_FLOOR;
            if (c->turn_gyro && !in.gyro_ok) c->turn_gyro = 0;
            if (c->turn_gyro && (angle >= tgt + 320 || angle < -150)) {
                follow_stop(c, WHY_TURN_ANGLE, now);
                break;
            }
            /* 小角度至少实转 1/3；低速时不再固定提前 11°。 */
            if (lead > tgt * 2 / 3) lead = tgt * 2 / 3;

            if (elapsed < PIVOT_KICK_MS && pwm < PIVOT_KICK_PWM) {
                pwm = PIVOT_KICK_PWM;
            } else if (c->turn_gyro && elapsed >= PIVOT_KICK_MS && elapsed < 180u &&
                       abs32(angle) < 20 && abs32(rate) < 150) {
                /* 尚未起转才在启动窗口内逐级加力，已有转速立即退出。 */
                if (pwm < PIVOT_KICK_PWM) pwm = PIVOT_KICK_PWM;
                pwm = clamp16(pwm + (int32_t)((elapsed - PIVOT_KICK_MS) / 40u + 1u) * 15,
                              PIVOT_MIN_PWM, PIVOT_MAX_PWM);
            } else if ((c->turn_gyro && angle >= slow_ang) || (!c->turn_gyro && elapsed >= 180u)) {
                pwm = slow_pwm;
                /* 只给九宫格慢转补力，不改变已验证的起跑、18° 短转和正常快转。 */
                if (st && (st->flags & FF_GRID) && tgt == 900 && c->turn_gyro &&
                    elapsed >= 350u && rate >= 0 && rate < 550 && tgt - angle > 60 &&
                    pwm < c->pivot_pwm) pwm = c->pivot_pwm;
            }

            c->left = (int16_t)(c->turn_dir * pwm);
            c->right = (int16_t)-c->left;

            if (c->departure_hits < 2u) {
                c->departure_hits = centered ? 0u : (uint8_t)(c->departure_hits + 1u);
            }

            line_hit = (uint8_t)(!opening && elapsed >= PIVOT_MIN_MS && c->departure_hits >= 2u &&
                                 narrow && !feature && abs32(in.position) <= 24 &&
                                 (c->turn_gyro ? angle + lead >= tgt - 20 : elapsed >= 180u));

            if (line_hit || (c->turn_gyro && angle + lead >= tgt)) {
                brake_motors(c);
                c->settle_nudge = 0;
                enter_state(c, FC_SETTLE, now);
                break;
            }
            if (elapsed >= PIVOT_TIMEOUT_MS) {
                follow_stop(c, WHY_TURN_TIMEOUT, now);
            }
        }
        break;

    case FC_SETTLE:
        {
            int32_t angle = turn_progress(c, in.yaw10);
            int32_t error = c->turn_target10 - angle;
            int32_t rate = (int32_t)in.gz_dps10 * c->yaw_sign * c->turn_dir;
            uint32_t since = c->settle_nudge ? now - c->settle_nudge_at : elapsed;
            if (!in.gyro_ok) c->turn_gyro = 0;

            /* 1=沿原方向补转，3=反向回调。最多一次，先制动再交接，不能带着反转输出进循线。 */
            if (c->settle_nudge == 1u || c->settle_nudge == 3u) {
                int16_t dir = c->settle_nudge == 1u ? 1 : -1;
                uint8_t done = c->turn_gyro ? dir * error <= brake_lead(dir * rate, PIVOT_BRAKE_LEAD_MS)
                                             : centered && !feature;
                if (done || since >= SETTLE_NUDGE_MAX_MS) {
                    brake_motors(c);
                    c->settle_nudge = 2u;
                    c->settle_nudge_at = now;
                } else {
                    c->left = (int16_t)(dir * c->turn_dir * PIVOT_SLOW_FLOOR);
                    c->right = (int16_t)-c->left;
                }
                break;
            }

            if (since < SETTLE_BRAKE_MS) brake_motors(c);
            else c->left = c->right = 0;
            if (since < SETTLE_WAIT_MS) break;

            /* 先校正航向，再由低速接线处理横向偏差。边探头压线不能豁免大角差。 */
            if (!c->settle_nudge && (c->turn_gyro ? abs32(error) > 40 : !centered)) {
                if (c->turn_gyro) c->settle_nudge = error > 0 ? 1u : 3u;
                else c->settle_nudge = narrow && in.position * c->turn_dir < 0 ? 3u : 1u;
                c->settle_nudge_at = now;
                break;
            }
            if (c->turn_gyro && abs32(error) > ((st && (st->flags & FF_OPENING)) ? 70 : 150)) {
                follow_stop(c, WHY_TURN_ANGLE, now);
                break;
            }
            c->line_yaw = c->turn_gyro
                        ? c->turn_yaw10 + c->turn_target10 * c->turn_dir * c->yaw_sign
                        : in.yaw10;
            ++c->turns;
            c->progress_at = now;
            advance_step(c, &in);
        }
        break;

    case FC_FINISH_OVER:
        if (c->grid_test_mm) {
            if (elapsed < TURN_BRAKE_MS) brake_motors(c);
            else {
                c->step_idx = c->total_steps;
                follow_stop(c, WHY_GRID_DONE, now);
            }
            break;
        }
        straight_gyro(c, &in, c->base);
        if (elapsed >= FINISH_OVER_MS) {
            brake_motors(c);
            follow_stop(c, WHY_FINISH_LINE, now);
        }
        break;

    default:
        follow_stop(c, WHY_USER, now);
        break;
    }
}

const char *follow_state_name(fc_state_t state)
{
    static const char *const names[] = {
        "WAIT", "LINE", "PUSH", "JUMP", "WAIT_T", "PIVOT", "SETTLE", "FINISH", "STOP"
    };
    return (unsigned)state <= FC_STOP ? names[state] : "?";
}

const char *follow_reason_name(fc_reason_t reason)
{
    static const char *const names[] = {
        "none", "user", "check_8_channels", "no_line", "turn_timeout_or_gyro_lost",
        "turn_over_limit", "step_timeout", "control_overrun", "no_progress",
        "run_timeout", "finish_line", "grid_done", "grid_entry_not_found", "grid_imu",
        "opening_imu", "first_edge_missing", "fork_missing", "landing_missing", "cross_missing"
    };
    return (unsigned)reason <= WHY_CROSS ? names[reason] : "?";
}

const char *follow_step_name(const follow_t *c)
{
    const final_step_t *st;
    if (c->free_follow) return "FREE_FOLLOW";
    st = current_step(c);
    return st ? st->name : "DONE";
}
