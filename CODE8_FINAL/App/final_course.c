#include "final_course.h"
#include "control_config.h"
#include <stddef.h>
#include <string.h>

/* ============================================================================
 *  2026 智能小车决赛赛道表驱动编排（共用转向表，按车道选里程窗口）
 *  九宫格按左道生成，右道只在固件镜像一次。p 切槽，!q 核对抽签格号。
 *  04_final_track_sim.py --restore-presets --build 可恢复 468 / 248 / 138 / 349。
 * ============================================================================ */

/* 1. 仅前段采用发车航向基准。首弯识别用发车里程，不受出框何时抓到窄线影响。
 * 斜边仅比探头前伸长 13 mm。车心沿 45° 定距走，末段降速，预留刹车滑行。 */
static const final_step_t PRE_START_STEPS[] = {
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, START_BOX_PUSH_MM, 320, FF_OPENING | FF_SLOW, "START_EXIT_BOX" },
    { FA_LINE_EVT,      FEV_RIGHT_EDGE,  0, PRE_EDGE_MIN_MM, PRE_EDGE_MAX_MM, FF_OPENING, "PRE_UP_39" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, PRE_ALIGN_MM, 110, FF_OPENING | FF_SLOW, "PRE_ALIGN_1" },
    { FA_TURN_ANGLE,    0,             450, 0, 0, FF_OPENING, "PRE_TURN_R45_1" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY, 450, 100, 120, FF_OPENING | FF_SLOW, "PRE_DIAG_15" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY, 450, 50 - PRE_DIAG_BRAKE_MM, 60, FF_OPENING | FF_CREEP, "PRE_ALIGN_2" },
    { FA_TURN_ANGLE,    0,             900, 0, 0, FF_OPENING, "PRE_TURN_R45_2" },
    { FA_LINE_EVT,      FEV_RIGHT_ARM, 900, 35, 260, FF_OPENING, "PRE_TO_FORK" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY, 900, 70, 110, FF_OPENING | FF_SLOW, "FORK_ALIGN" }
};

/* 2A. 三选一岔口：顶部 60cm 唯一允许离线直线飞跃大捷径（省约 1.2m + 两次 90°刹车） */
static const final_step_t FORK_SHORTCUT_STEPS[] = {
    { FA_BLIND_JUMP,    FEV_DIST_ONLY, 900, SHORTCUT_MIN_MM, SHORTCUT_MAX_MM, FF_OPENING, "TOP_60CM_JUMP" },
    { FA_LINE_EVT,      FEV_ANY_FEATURE, 0, FORK_TO_X_MIN_MM, FORK_TO_X_MAX_MM, FF_AFTER_JUMP, "TO_TRI_CROSS" }
};

/* LINE 只计当前动作中的里程。原地转后探头已在车心前方，直穿后已走过一段。
 * 每个窗口中仍需传感器事件。容差包含刹车偏差、触发延迟及贴线误差。 */
#define WINDOW(ref, early, late) ((ref) - (early)), ((ref) + (late))
#define AFTER_TURN(mm)           ((mm) - SENSOR_TO_PIVOT_MM)
#define AFTER_X(mm)              ((mm) - TRI_CROSS_PUSH_MM)

/* 2B. 三选一岔口：稳妥实线 U 弯备选（按 j 键关闭捷径时启用） */
static const final_step_t FORK_UBEND_STEPS[] = {
    { FA_TURN_ANGLE,    0,  900, 0, 0, FF_NONE, "UBEND_IN_R90" },
    { FA_LINE_EVT,      FEV_ANY_FEATURE | FEV_LOST_LINE, 0, 460, 760, FF_SLOW, "UBEND_DOWN_60" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, 90, 130, FF_SLOW, "UBEND_ALIGN1" },
    { FA_TURN_ANGLE,    0, -900, 0, 0, FF_NONE, "UBEND_BOT_L90" },
    { FA_LINE_EVT,      FEV_ANY_FEATURE | FEV_LOST_LINE, 0, 460, 760, FF_SLOW, "UBEND_ACROSS_60" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, 90, 130, FF_SLOW, "UBEND_ALIGN2" },
    { FA_TURN_ANGLE,    0, -900, 0, 0, FF_NONE, "UBEND_UP_L90" },
    { FA_LINE_EVT,      FEV_ANY_FEATURE | FEV_LOST_LINE, 0, 460, 760, FF_SLOW, "UBEND_UP_60" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, 90, 130, FF_SLOW, "UBEND_ALIGN3" },
    { FA_TURN_ANGLE,    0,  900, 0, 0, FF_NONE, "UBEND_OUT_R90" },
    { FA_LINE_EVT,      FEV_ANY_FEATURE, 0, WINDOW(AFTER_TURN(TRACK_AB_MM - 600), 180, 200), FF_SLOW, "TO_TRI_CROSS" }
};

/* 3. 60°交叉等边三角环（边长 50cm） + 1.50m 直道进入九宫格左顶点 */
static const final_step_t TRI_AND_APPROACH_STEPS[] = {
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, TRI_CROSS_PUSH_MM, 180, FF_NONE, "TRI_CROSS_1" },
    { FA_LINE_EVT,      FEV_ANY_FEATURE | FEV_LOST_LINE, 0, WINDOW(AFTER_X(TRACK_BC_MM), 130, 150), FF_SLOW, "TRI_RIGHT_EDGE" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "TRI_ALIGN_1" },
    { FA_TURN_ANGLE,    0, -1200, 0, 0, FF_NONE, "TRI_TURN_L120_1" },
    { FA_LINE_EVT,      FEV_ANY_FEATURE | FEV_LOST_LINE, 0, WINDOW(AFTER_TURN(TRACK_CD_MM), 140, 160), FF_SLOW, "TRI_TOP_EDGE" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "TRI_ALIGN_2" },
    { FA_TURN_ANGLE,    0, -1200, 0, 0, FF_NONE, "TRI_TURN_L120_2" },
    /* 向下穿过原交叉口再继续走到左下折角 */
    { FA_LINE_EVT,      FEV_ANY_FEATURE, 0, WINDOW(AFTER_TURN(TRACK_DB_MM), 140, 160), FF_SLOW, "TRI_TO_CROSS2" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, TRI_CROSS_PUSH_MM, 180, FF_NONE, "TRI_CROSS_2" },
    { FA_LINE_EVT,      FEV_ANY_FEATURE | FEV_LOST_LINE, 0, WINDOW(AFTER_X(TRACK_BE_MM), 120, 150), FF_SLOW, "TRI_EXIT_ARM" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "TRI_ALIGN_3" },
    { FA_TURN_ANGLE,    0, -1200, 0, 0, FF_NONE, "TRI_EXIT_L120" },
    /* E→F 直道，沿用单测的慢速入口和 80 mm 对齐 */
    { FA_LINE_EVT,      FEV_ANY_FEATURE, 0, WINDOW(AFTER_TURN(TRACK_EF_MM), 240, 270), FF_SLOW | FF_GRID_ENTRY | FF_FAST_MID, "TO_GRID_ENTRY" },
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, 80, 120, FF_SLOW | FF_GRID_ENTRY, "GRID_ENTRY_ALIGN" }
};

/* ============================================================================
 *  4. 九宫格 4 套预存路线（按抽签号选槽，现场可单独替换）
 *  每条边只认一次真实路口。按下一条边的方向选择短直穿或转前对齐。
 * ============================================================================ */
#define G_EDGE(tag, push_mm, extra) \
    { FA_LINE_EVT, FEV_ANY_FEATURE, 0, GRID_STEP_MIN_MM, GRID_STEP_MAX_MM, FF_SLOW | FF_GRID, tag }, \
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY, 0, push_mm, 180, FF_SLOW | FF_GRID | extra, tag "_C" }

#define G_STEP_PASS(tag) G_EDGE(tag, GRID_PASS_PUSH_MM, FF_NONE)
#define G_STEP_SLOW(tag) G_EDGE(tag, GRID_CROSS_PUSH_MM, FF_GRID_ALIGN)

#define G_TURN(deg10, tag) \
    { FA_TURN_ANGLE, 0, (deg10), 0, 0, FF_GRID, tag }

/* 由 04_final_track_sim.py 生成。途中经过出口顶点时仍须执行完动作表。 */
/* GRID_PLAN_1_BEGIN */
/* 抽签 468，逐格闭合 4-8-6，18 步，13 次直角转向，进出各 45 度 */
static const final_step_t GRID_PLAN_1[] = {
    G_TURN(450, "G1_IN"),
    G_STEP_PASS("G1_S01"),
    G_STEP_SLOW("G1_S02"),
    G_TURN(-900, "G1_T01"),
    G_STEP_SLOW("G1_S03"),
    G_TURN(-900, "G1_T02"),
    G_STEP_SLOW("G1_S04"),
    G_TURN(-900, "G1_T03"),
    G_STEP_SLOW("G1_S05"),
    G_TURN(-900, "G1_T04"),
    G_STEP_SLOW("G1_S06"),
    G_TURN(-900, "G1_T05"),
    G_STEP_PASS("G1_S07"),
    G_STEP_SLOW("G1_S08"),
    G_TURN(900, "G1_T06"),
    G_STEP_SLOW("G1_S09"),
    G_TURN(900, "G1_T07"),
    G_STEP_SLOW("G1_S10"),
    G_TURN(900, "G1_T08"),
    G_STEP_SLOW("G1_S11"),
    G_TURN(900, "G1_T09"),
    G_STEP_PASS("G1_S12"),
    G_STEP_SLOW("G1_S13"),
    G_TURN(-900, "G1_T10"),
    G_STEP_SLOW("G1_S14"),
    G_TURN(-900, "G1_T11"),
    G_STEP_SLOW("G1_S15"),
    G_TURN(-900, "G1_T12"),
    G_STEP_PASS("G1_S16"),
    G_STEP_SLOW("G1_S17"),
    G_TURN(-900, "G1_T13"),
    G_STEP_SLOW("G1_S18"),
    G_TURN(450, "G1_OUT")
};
/* GRID_PLAN_1_END */

/* GRID_PLAN_2_BEGIN */
/* 抽签 248，逐格闭合 4-2-8，18 步，13 次直角转向，进出各 45 度 */
static const final_step_t GRID_PLAN_2[] = {
    G_TURN(450, "G2_IN"),
    G_STEP_SLOW("G2_S01"),
    G_TURN(-900, "G2_T01"),
    G_STEP_SLOW("G2_S02"),
    G_TURN(900, "G2_T02"),
    G_STEP_SLOW("G2_S03"),
    G_TURN(900, "G2_T03"),
    G_STEP_SLOW("G2_S04"),
    G_TURN(900, "G2_T04"),
    G_STEP_SLOW("G2_S05"),
    G_TURN(900, "G2_T05"),
    G_STEP_PASS("G2_S06"),
    G_STEP_SLOW("G2_S07"),
    G_TURN(-900, "G2_T06"),
    G_STEP_SLOW("G2_S08"),
    G_TURN(-900, "G2_T07"),
    G_STEP_SLOW("G2_S09"),
    G_TURN(-900, "G2_T08"),
    G_STEP_PASS("G2_S10"),
    G_STEP_PASS("G2_S11"),
    G_STEP_SLOW("G2_S12"),
    G_TURN(-900, "G2_T09"),
    G_STEP_SLOW("G2_S13"),
    G_TURN(-900, "G2_T10"),
    G_STEP_SLOW("G2_S14"),
    G_TURN(-900, "G2_T11"),
    G_STEP_SLOW("G2_S15"),
    G_TURN(-900, "G2_T12"),
    G_STEP_SLOW("G2_S16"),
    G_TURN(-900, "G2_T13"),
    G_STEP_PASS("G2_S17"),
    G_STEP_SLOW("G2_S18"),
    G_TURN(450, "G2_OUT")
};
/* GRID_PLAN_2_END */

/* GRID_PLAN_3_BEGIN */
/* 抽签 138，逐格闭合 1-3-8，18 步，12 次直角转向，进出各 45 度 */
static const final_step_t GRID_PLAN_3[] = {
    G_TURN(450, "G3_IN"),
    G_STEP_SLOW("G3_S01"),
    G_TURN(-900, "G3_T01"),
    G_STEP_SLOW("G3_S02"),
    G_TURN(-900, "G3_T02"),
    G_STEP_SLOW("G3_S03"),
    G_TURN(-900, "G3_T03"),
    G_STEP_SLOW("G3_S04"),
    G_TURN(-900, "G3_T04"),
    G_STEP_SLOW("G3_S05"),
    G_TURN(-900, "G3_T05"),
    G_STEP_PASS("G3_S06"),
    G_STEP_PASS("G3_S07"),
    G_STEP_SLOW("G3_S08"),
    G_TURN(-900, "G3_T06"),
    G_STEP_SLOW("G3_S09"),
    G_TURN(-900, "G3_T07"),
    G_STEP_SLOW("G3_S10"),
    G_TURN(-900, "G3_T08"),
    G_STEP_PASS("G3_S11"),
    G_STEP_PASS("G3_S12"),
    G_STEP_SLOW("G3_S13"),
    G_TURN(900, "G3_T09"),
    G_STEP_SLOW("G3_S14"),
    G_TURN(900, "G3_T10"),
    G_STEP_SLOW("G3_S15"),
    G_TURN(900, "G3_T11"),
    G_STEP_PASS("G3_S16"),
    G_STEP_SLOW("G3_S17"),
    G_TURN(900, "G3_T12"),
    G_STEP_SLOW("G3_S18"),
    G_TURN(-450, "G3_OUT")
};
/* GRID_PLAN_3_END */

/* GRID_PLAN_4_BEGIN */
/* 抽签 349，逐格闭合 4-3-9，18 步，12 次直角转向，进出各 45 度 */
static const final_step_t GRID_PLAN_4[] = {
    G_TURN(-450, "G4_IN"),
    G_STEP_SLOW("G4_S01"),
    G_TURN(900, "G4_T01"),
    G_STEP_PASS("G4_S02"),
    G_STEP_SLOW("G4_S03"),
    G_TURN(900, "G4_T02"),
    G_STEP_SLOW("G4_S04"),
    G_TURN(900, "G4_T03"),
    G_STEP_SLOW("G4_S05"),
    G_TURN(900, "G4_T04"),
    G_STEP_PASS("G4_S06"),
    G_STEP_PASS("G4_S07"),
    G_STEP_SLOW("G4_S08"),
    G_TURN(-900, "G4_T05"),
    G_STEP_SLOW("G4_S09"),
    G_TURN(-900, "G4_T06"),
    G_STEP_SLOW("G4_S10"),
    G_TURN(-900, "G4_T07"),
    G_STEP_PASS("G4_S11"),
    G_STEP_PASS("G4_S12"),
    G_STEP_SLOW("G4_S13"),
    G_TURN(-900, "G4_T08"),
    G_STEP_SLOW("G4_S14"),
    G_TURN(-900, "G4_T09"),
    G_STEP_SLOW("G4_S15"),
    G_TURN(-900, "G4_T10"),
    G_STEP_SLOW("G4_S16"),
    G_TURN(-900, "G4_T11"),
    G_STEP_SLOW("G4_S17"),
    G_TURN(-900, "G4_T12"),
    G_STEP_SLOW("G4_S18"),
    G_TURN(450, "G4_OUT")
};
/* GRID_PLAN_4_END */

/* ============================================================================
 *  5. 平行虚线干扰 U 弯段 -> 上正五边形 + 下正六边形直通出口 -> 底部超长冲刺直道
 * ============================================================================ */
/* 每行两列依次为 A/B，同名步骤保留旧日志标签，标签数字不再表示实测值。
 * 常量表不改写，切道或切题时不沿用上一次的距离。 */
#define BOTH(...) { { __VA_ARGS__ }, { __VA_ARGS__ } }
#define DASH_LINE(mm, early, late, tag) \
    { FA_LINE_EVT, FEV_ANY_FEATURE | FEV_LOST_LINE, 0, WINDOW(AFTER_TURN(mm), early, late), \
      FF_SLOW | FF_ANTI_DASHED, tag }
#define HEX_CORNER(lo, hi, tag) \
    { FA_LINE_EVT, FEV_ANY_FEATURE | FEV_LOST_LINE, 0, lo, hi, FF_SLOW | FF_HEX_OUTER, tag }
#define HEX_TURN(angle, tag) { FA_TURN_ANGLE, 0, angle, 0, 0, FF_NONE, tag }
#define SHORT_EXIT(mm) \
    { FA_STRAIGHT_PUSH, FEV_DIST_ONLY, 0, (mm) - HEX_NO_COAST_MM, (mm), \
      FF_SLOW | FF_SHORT_EXIT, "HEX_EXIT_DROP_13" }

static const final_step_t POST_GRID_STEPS[][2] = {
    /* 出九宫格右走 30cm -> 右转 90° */
    BOTH(FA_LINE_EVT,      FEV_ANY_FEATURE | FEV_LOST_LINE, 0, WINDOW(AFTER_TURN(TRACK_GH_MM), 80, 130), FF_SLOW, "POST_U_30"),
    BOTH(FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "POST_ALIGN1"),
    BOTH(FA_TURN_ANGLE,    0,  900, 0, 0, FF_NONE, "POST_R90_1"),
    /* H→I→J→K 沿实线走。虚线量尺基准与实线转角的偏移暂由窗口吸收。 */
    { DASH_LINE(TRACK_A_HI_REF_MM, 180, 170, "ANTI_DASH_DOWN80"),
      DASH_LINE(TRACK_B_HI_REF_MM, 180, 170, "ANTI_DASH_DOWN80") },
    BOTH(FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "POST_ALIGN2"),
    BOTH(FA_TURN_ANGLE,    0, -900, 0, 0, FF_NONE, "POST_L90_1"),
    { DASH_LINE(TRACK_A_IJ_REF_MM, 210, 180, "ANTI_DASH_RIGHT70"),
      DASH_LINE(TRACK_B_IJ_REF_MM, 210, 180, "ANTI_DASH_RIGHT70") },
    BOTH(FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "POST_ALIGN3"),
    BOTH(FA_TURN_ANGLE,    0, -900, 0, 0, FF_NONE, "POST_L90_2"),
    { DASH_LINE(TRACK_A_JK_REF_MM, 245, 235, "POST_UP_140"),
      DASH_LINE(TRACK_B_JK_REF_MM, 245, 235, "POST_UP_140") },
    BOTH(FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "POST_ALIGN4"),
    BOTH(FA_TURN_ANGLE,    0,  900, 0, 0, FF_NONE, "POST_R90_2"),
    /* K 后沿实线搜斜支口，不用图 4 的红线距离替代路口事件。 */
    BOTH(FA_LINE_EVT, FEV_BRANCH, 0, AFTER_TURN(TRACK_KL_CAD_MM) - 130,
         AFTER_TURN(TRACK_RED4_REF_MM) + 175, FF_SLOW, "TO_HEX_ENTRY"),

    /* 顶边和第一转不改角度。以下左右均为虚拟 A 道，B 只在输入输出时镜像。 */
    BOTH(FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, 80, 120, FF_SLOW, "HEX_TOP_PUSH"),
    BOTH(FA_LINE_EVT,      FEV_ANY_FEATURE | FEV_LOST_LINE, 0, 90, 320, FF_SLOW, "HEX_TOP_25"),
    BOTH(FA_STRAIGHT_PUSH, FEV_DIST_ONLY,   0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "HEX_TOP_ALIGN"),
    BOTH(FA_TURN_ANGLE,    0, HEX_FIRST_DEG10, 0, 0, FF_HEX_TOP_TURN, "HEX_UP_R72_1"),
    { HEX_CORNER(HEX_UP1_MIN_MM, HEX_UP1_MAX_MM, "HEX_UP_R1"),
      HEX_CORNER(HEX_UP1_MIN_MM, HEX_UP1_MAX_MM, "HEX_UP_R1") },
    BOTH(FA_STRAIGHT_PUSH, FEV_DIST_ONLY, 0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "HEX_UP_ALIGN"),
    { HEX_TURN(HEX_A_UP2_DEG10, "HEX_UP_R72_2"), HEX_TURN(HEX_B_UP2_DEG10, "HEX_UP_R72_2") },
    BOTH(FA_LINE_EVT, FEV_ANY_FEATURE, 0, HEX_X_MIN_MM, HEX_X_MAX_MM, FF_SLOW | FF_HEX_X, "HEX_UP_R2"),
    BOTH(FA_STRAIGHT_PUSH, FEV_DIST_ONLY, 0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "HEX_X_ALIGN"),
    { HEX_TURN(HEX_A_X_DEG10, "HEX_X_L108"), HEX_TURN(HEX_B_X_DEG10, "HEX_X_L108") },
    { HEX_CORNER(HEX_A_DN1_MIN_MM, HEX_A_DN1_MAX_MM, "HEX_DN_R1"),
      HEX_CORNER(HEX_B_DN1_MIN_MM, HEX_B_DN1_MAX_MM, "HEX_DN_R1") },
    BOTH(FA_STRAIGHT_PUSH, FEV_DIST_ONLY, 0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "HEX_DN_ALIGN"),
    { HEX_TURN(HEX_A_DN_DEG10, "HEX_DN_R72"), HEX_TURN(HEX_B_DN_DEG10, "HEX_DN_R72") },
    { HEX_CORNER(HEX_DN2_MIN_MM, HEX_DN2_MAX_MM, "HEX_DN_R2"),
      HEX_CORNER(HEX_DN2_MIN_MM, HEX_DN2_MAX_MM, "HEX_DN_R2") },
    BOTH(FA_STRAIGHT_PUSH, FEV_DIST_ONLY, 0, TURN_ALIGN_PUSH_MM, TURN_ALIGN_MAX_MM, FF_SLOW, "HEX_EXIT_IN_ALIGN"),
    { { FA_TURN_ANGLE, 0, HEX_A_EXIT_DEG10, 0, 0, FF_HEX_NO_TURN, "HEX_EXIT_L18" },
      { FA_TURN_ANGLE, 0, HEX_B_EXIT_DEG10, 0, 0, FF_HEX_NO_TURN, "HEX_EXIT_L18" } },
    { SHORT_EXIT(TRACK_A_NO_MM), SHORT_EXIT(TRACK_B_NO_MM) },
    BOTH(FA_TURN_ANGLE,    0,  900, 0, 0, FF_HEX_FINAL_TURN, "HEX_EXIT_R90"),
    BOTH(FA_SPRINT_FINISH, FEV_LOST_LINE | FEV_ANY_FEATURE, 0, FINISH_SPRINT_MIN_MM, 6800, FF_NONE, "FINAL_SPRINT")
};
#undef BOTH
#undef DASH_LINE
#undef SHORT_EXIT
#undef HEX_CORNER
#undef HEX_TURN
#undef WINDOW
#undef AFTER_TURN
#undef AFTER_X

typedef struct {
    const final_step_t *steps;
    uint16_t count;
} step_slice_t;

#define ARRAY_COUNT(a) ((uint16_t)(sizeof(a) / sizeof((a)[0])))

static void get_grid_slice(uint8_t plan, step_slice_t *out)
{
    switch (plan % FINAL_GRID_PLANS) {
    case 0:  out->steps = GRID_PLAN_1; out->count = ARRAY_COUNT(GRID_PLAN_1); break;
    case 1:  out->steps = GRID_PLAN_2; out->count = ARRAY_COUNT(GRID_PLAN_2); break;
    case 2:  out->steps = GRID_PLAN_3; out->count = ARRAY_COUNT(GRID_PLAN_3); break;
    default: out->steps = GRID_PLAN_4; out->count = ARRAY_COUNT(GRID_PLAN_4); break;
    }
}

/* 蓝牙单测与全图共用入口对齐和完整格内动作表。只有执行完 OUT 才接出口直线。 */
uint16_t grid_test_total(uint8_t grid_plan)
{
    step_slice_t grid;
    get_grid_slice(grid_plan, &grid);
    return (uint16_t)(grid.count + 3u);
}

const final_step_t *grid_test_get(uint8_t grid_plan, uint16_t index)
{
    static const final_step_t approach =
        { FA_LINE_EVT, FEV_ANY_FEATURE, 0, 100, 600, FF_SLOW | FF_GRID_ENTRY, "GRID_APPROACH" };
    static const final_step_t exit_line =
        { FA_LINE_EVT, FEV_DIST_ONLY, 0, 100, 120, FF_SLOW, "GRID_EXIT" };
    step_slice_t grid;
    if (index == 0u) return &approach;
    if (index == 1u) return &TRI_AND_APPROACH_STEPS[ARRAY_COUNT(TRI_AND_APPROACH_STEPS) - 1u];
    get_grid_slice(grid_plan, &grid);
    index -= 2u;
    if (index < grid.count) return &grid.steps[index];
    return index == grid.count ? &exit_line : NULL;
}

uint16_t final_course_total(uint8_t shortcut_en, uint8_t grid_plan)
{
    step_slice_t grid;
    uint16_t fork_cnt = shortcut_en ? ARRAY_COUNT(FORK_SHORTCUT_STEPS) : ARRAY_COUNT(FORK_UBEND_STEPS);
    get_grid_slice(grid_plan, &grid);
    return (uint16_t)(ARRAY_COUNT(PRE_START_STEPS) + fork_cnt +
                      ARRAY_COUNT(TRI_AND_APPROACH_STEPS) + grid.count +
                      ARRAY_COUNT(POST_GRID_STEPS));
}

const final_step_t *final_course_get(uint8_t shortcut_en, uint8_t grid_plan, uint16_t index, uint8_t mirror)
{
    step_slice_t grid;
    const final_step_t *fork_steps = shortcut_en ? FORK_SHORTCUT_STEPS : FORK_UBEND_STEPS;
    uint16_t fork_cnt = shortcut_en ? ARRAY_COUNT(FORK_SHORTCUT_STEPS) : ARRAY_COUNT(FORK_UBEND_STEPS);
    get_grid_slice(grid_plan, &grid);

    if (index < ARRAY_COUNT(PRE_START_STEPS)) return &PRE_START_STEPS[index];
    index = (uint16_t)(index - ARRAY_COUNT(PRE_START_STEPS));

    if (index < fork_cnt) return &fork_steps[index];
    index = (uint16_t)(index - fork_cnt);

    if (index < ARRAY_COUNT(TRI_AND_APPROACH_STEPS)) return &TRI_AND_APPROACH_STEPS[index];
    index = (uint16_t)(index - ARRAY_COUNT(TRI_AND_APPROACH_STEPS));

    if (index < grid.count) return &grid.steps[index];
    index = (uint16_t)(index - grid.count);

    if (index < ARRAY_COUNT(POST_GRID_STEPS)) return &POST_GRID_STEPS[index][mirror ? 1 : 0];
    return NULL;
}

const char *final_grid_plan_name(uint8_t grid_plan)
{
    static const char *const names[FINAL_GRID_PLANS] = {
        "PLAN1(468)", "PLAN2(248)", "PLAN3(138)", "PLAN4(349)"
    };
    return names[grid_plan % FINAL_GRID_PLANS];
}

/* 从实时槽名读取抽签号，临时换题后也能直接选择。 */
int grid_ticket_plan(const char *digits)
{
    uint8_t i;
    for (i = 0; i < FINAL_GRID_PLANS; ++i) {
        const char *p = strchr(final_grid_plan_name(i), '(');
        if (p && !strncmp(p + 1, digits, 3u) && p[4] == ')') return i;
    }
    return -1;
}

/* X + 三位抽签号 + 镜像位 + 三位直推距离。无效指令绝不退回全程发车。 */
uint16_t grid_request_mm(const char *line, uint8_t plan, uint8_t mirror)
{
    uint16_t mm = 0;
    uint8_t i;
    if (strlen(line) != 8u || line[0] != 'X' || line[4] != '0' + mirror ||
        grid_ticket_plan(line + 1) != plan) return 0;
    for (i = 5; i < 8; ++i) {
        if (line[i] < '0' || line[i] > '9') return 0;
        mm = (uint16_t)(mm * 10 + line[i] - '0');
    }
    return (mm >= 90u && mm <= 140u) ? mm : 0;
}
