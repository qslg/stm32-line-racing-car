#ifndef FINAL_COURSE_H
#define FINAL_COURSE_H
#include <stdint.h>

/* 决赛动作类型 */
typedef enum {
    FA_LINE_EVT = 0,     /* 循线直到满足事件与最小里程 */
    FA_STRAIGHT_PUSH,    /* 陀螺仪锁直定距短推（出框 / 过交叉点） */
    FA_BLIND_JUMP,       /* 顶部 60cm 唯一离线飞跃捷径 */
    FA_TURN_ANGLE,       /* 任意角度刹车+陀螺仪闭环原地转（arg 单位 0.1 度，正右负左） */
    FA_SPRINT_FINISH     /* 底部大直道满速冲刺至终点线 */
} final_act_t;

/* 触发条件掩码（FA_LINE_EVT 使用） */
#define FEV_ANY_FEATURE     0x01u   /* 任意宽臂 / 十字 / T 口（arms != 0 或 n >= 5） */
#define FEV_LEFT_ARM        0x02u   /* 出现左臂 */
#define FEV_RIGHT_ARM       0x04u   /* 出现右臂 */
#define FEV_LOST_LINE       0x08u   /* 断头全蓝丢线 */
#define FEV_DIST_ONLY       0x10u   /* 仅靠里程到达推进 */
#define FEV_RIGHT_EDGE      0x20u   /* 起点斜折线，虚拟右侧窄线 */

#define FEV_BRANCH          0x40u   /* 直行主线仍在中间，同时有侧向分支 */

/* 附加控制标志位 */
#define FF_SHORT_EXIT       0x100u  /* N→O 短直推，必须锁航向 */
#define FF_HEX_OUTER       0x200u  /* 外角，可用断线确认 */
#define FF_HEX_X           0x400u  /* X 口只收光学特征 */
#define FF_HEX_TOP_TURN    0x800u  /* 记住顶边航向 */
#define FF_HEX_NO_TURN    0x1000u  /* N 点转向短竖段 */
#define FF_HEX_FINAL_TURN 0x2000u  /* O 点转弯时检查是否提前扫过冲刺线 */
#define FF_FAST_MID       0x4000u  /* 仅 EF 直线中段可选提速 */
#define FF_NONE             0x00u
#define FF_SLOW             0x01u   /* 本段使用 APPROACH_PWM 稳速过弯 */
#define FF_ANTI_DASHED      0x02u   /* 开启平行虚线抗干扰：多团时锁最近主线团 */
#define FF_OPENING          0x04u   /* 出框至缺口，arg 为相对发车的累计目标航向 */
#define FF_AFTER_JUMP       0x08u   /* 接线后到三角交叉，事件里程从岔口量 */
#define FF_CREEP            0x10u   /* 短斜边末端提前收速 */
#define FF_GRID_ENTRY       0x20u   /* 九宫格入口及其对齐 */
#define FF_GRID             0x40u   /* 格内循线、短推、转向 */
#define FF_GRID_ALIGN       0x80u   /* 格内转弯前对齐，单测可覆盖距离 */

typedef struct {
    uint8_t act;          /* final_act_t */
    uint8_t ev_mask;      /* 触发事件掩码 */
    int16_t arg;          /* 0.1度，正右负左。FF_OPENING 用累计角，普通转弯用相对角 */
    uint16_t min_mm;      /* 防误触最小里程 (mm) */
    uint16_t max_mm;      /* 超时/兜底最大里程 (mm) */
    uint16_t flags;        /* FF_* 标志位 */
    const char *name;     /* 步骤名称（蓝牙日志调试可见） */
} final_step_t;

enum {
    FINAL_GRID_PLANS = 4
};

/* mirror 选择本赛道的里程参数。转向符号仍由控制器在输入、输出端镜像。 */
const final_step_t *final_course_get(uint8_t shortcut_en, uint8_t grid_plan, uint16_t index, uint8_t mirror);
uint16_t final_course_total(uint8_t shortcut_en, uint8_t grid_plan);
const char *final_grid_plan_name(uint8_t grid_plan);
uint16_t grid_test_total(uint8_t grid_plan);
const final_step_t *grid_test_get(uint8_t grid_plan, uint16_t index);
int grid_ticket_plan(const char *digits);
uint16_t grid_request_mm(const char *line, uint8_t plan, uint8_t mirror);

#endif
