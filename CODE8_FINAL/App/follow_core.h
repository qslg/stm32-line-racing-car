#ifndef FOLLOW_CORE_H
#define FOLLOW_CORE_H
#include <stdint.h>
#include "control_config.h"
#include "final_course.h"

typedef enum {
    FC_WAIT = 0,
    FC_LINE,
    FC_PUSH,
    FC_JUMP,
    FC_CORNER_WAIT,
    FC_PIVOT,
    FC_SETTLE,
    FC_FINISH_OVER,
    FC_STOP
} fc_state_t;

typedef enum {
    WHY_NONE = 0,
    WHY_USER,
    WHY_CAL,
    WHY_NO_LINE,
    WHY_TURN_TIMEOUT,
    WHY_TURN_ANGLE,
    WHY_STEP_TIMEOUT,
    WHY_TIMING,
    WHY_NO_PROGRESS,
    WHY_RUN_TIMEOUT,
    WHY_FINISH_LINE,
    WHY_GRID_DONE,
    WHY_GRID_ENTRY,
    WHY_GRID_IMU,
    WHY_OPEN_IMU,
    WHY_PRE_EDGE,
    WHY_FORK,
    WHY_LANDING,
    WHY_CROSS
} fc_reason_t;

typedef struct {
    uint32_t now;
    uint8_t mask, calibrated, right_channel, gyro_ok;
    int16_t position;
    int32_t yaw10;
    int16_t gz_dps10;
    int32_t dist_mm;
} follow_input_t;

typedef struct {
    fc_state_t state;
    fc_reason_t why;
    uint32_t entered, started_at, last_tick, last_white_at, progress_at;
    uint16_t advance_ms;
    int16_t left, right, base, sprint_pwm, pivot_pwm, filtered, history[6];
    uint8_t hist_i;
    int16_t line_kp, line_kd, line_knl, line_kgz;

    /* 决赛配置开关（均支持蓝牙快捷键实时切换与 Flash 保存） */
    uint8_t mirror;       /* 0=A赛道, 1=左右镜像B赛道 */
    uint8_t grid_plan;    /* 0..3 对应九宫格 PLAN 1..4 */
    uint8_t shortcut_en;  /* 1=启用顶部60cm飞跃捷径, 0=走实线U弯 */
    uint8_t free_follow;  /* 0=决赛全自动路线, 1=纯循线调试模式(宿舍测试用) */
    uint8_t arc_en;       /* 0=默认刹停原地转，1=允许连续切弯(蓝牙 k 键切换) */
    uint8_t fast_mode;    /* FAST_OFF / FAST_END / FAST_FULL */
    uint8_t fast_hits;    /* 本段连续稳定帧数 */
    int16_t fast_extra;   /* 本帧增加的巡航目标 */
    uint8_t turn_arc;     /* 当前转向是否为弧线模式 */
    uint16_t grid_test_mm; /* 仅本趟蓝牙单测有效。0 表示正常模式，不写 Flash */

    uint16_t step_idx;
    uint16_t total_steps;
    int32_t step_start_mm;
    int32_t start_mm, start_yaw10; /* 每次发车重建，航向在虚拟 A 道坐标系中 */
    int32_t fork_mm;               /* 确认近端支线时的里程，不含后续直推 */
    int32_t landing_first_mm;      /* 最近一次连续窄线的第一帧里程 */
    int32_t hex_top_yaw10;    /* 本趟顶边参考，只用于 N 点转向 */
    int32_t hex_white_mm;     /* 外角最后一帧白线里程 */
    uint8_t hex_top_valid;
    uint8_t sprint_short;     /* O 点转完前就扫到了直道，回线方向取反 */
    uint8_t hex_cut_mm;       /* 仅对紧接着的一次 FC_PUSH 生效 */
    int32_t line_yaw;
    int32_t turn_yaw10;
    int16_t turn_target10;
    int8_t turn_dir;
    int8_t yaw_sign;
    uint8_t turn_gyro;
    uint8_t departure_hits;
    uint8_t narrow_hits;
    uint8_t grid_armed;   /* 本段已连续看到居中窄线，允许识别新路口 */
    uint8_t settle_nudge;
    uint32_t settle_nudge_at;
    uint8_t evt_hits;
    uint8_t lost_hits;
    uint8_t was_lost;
    uint8_t reacquiring;  /* 停转或越过缺口后，低速找回中线 */
    int8_t edge_dir;      /* 宿舍单侧宽线或边缘线的最近方向 */
    uint32_t edge_at;
    uint16_t turns;
} follow_t;

void follow_init(follow_t *c, uint32_t now);
uint8_t follow_start_shape(uint8_t calibrated, uint8_t right_channel);
uint8_t follow_start(follow_t *c, const follow_input_t *in);
uint8_t follow_grid_start(follow_t *c, const follow_input_t *in, uint16_t push_mm);
void follow_stop(follow_t *c, fc_reason_t why, uint32_t now);
void follow_step(follow_t *c, const follow_input_t *in);
const char *follow_state_name(fc_state_t state);
const char *follow_reason_name(fc_reason_t reason);
const char *follow_step_name(const follow_t *c);

#endif
