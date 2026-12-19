#ifndef CONTROL_CONFIG_H
#define CONTROL_CONFIG_H

/* 全部电机参数单位为千分比 PWM（0~1000），非实测速度 */
#define SENSOR_SETTLE_US        50u
#define SENSOR_BLUE_FRAMES      15u
#define SENSOR_WHITE_FRAMES     6u

/* 传感器默认值：根据实车蓝底 11111111、最右侧 X8 固化，开机即用免标定 */
#define DEFAULT_BLUE_MASK       0xFFu
#define DEFAULT_RIGHT_CHANNEL   8u

/* 特殊控制值：表示 L298N 主动电子短接刹车（IN1=1, IN2=1, PWM=100%） */
#define MOTOR_BRAKE_PWM         30000

/* 巡线与直行速度 */
#define FOLLOW_PWM              400
#define FOLLOW_MIN_PWM          320
#define FOLLOW_MAX_PWM          500
#define ROLL_MIN_PWM            220
#define LINE_MIN_PWM            (-200)
#define LINE_MAX_PWM            630
#define LINE_TURN_LIMIT         320
#define APPROACH_PWM            370

/* 决赛底部超长直道冲刺档速度（12/18 实测约 6.8 m，原档可用蓝牙 ( / ) 微调） */
#define SPRINT_PWM              560
#define SPRINT_MIN_PWM          440
#define SPRINT_MAX_PWM          630

/* 12/18 只改闭环巡航目标。原档、速度环、左右轮限幅和转弯动作保持原值。 */
#define FAST_OFF                 0u
#define FAST_END                 1u     /* 末段直线 */
#define FAST_FULL                2u     /* 再加 EF 中段 */
#define FAST_SPRINT_PWM          620
#define FAST_GRID_IN_PWM         510
#define FAST_STABLE_TICKS         12u   /* 连续约 120 ms */
#define FAST_RISE_PER_TICK         8
#define FAST_RAMP_DOWN_MM        100
#define FAST_STRAIGHT_IN_MM      180
#define FAST_BEFORE_EVENT_MM     300    /* 相对最早可判路口里程，非名义边长 */
#define FAST_SPRINT_IN_MM        350
#define FAST_SPRINT_OUT_MM      6300
#if FAST_SPRINT_PWM > SPRINT_MAX_PWM || FAST_SPRINT_PWM > LINE_MAX_PWM || FAST_GRID_IN_PWM > LINE_MAX_PWM || FAST_JK_PWM > LINE_MAX_PWM
#error Straight boost exceeds existing command limits
#endif

/* ML 在线可调循迹核心参数（兼容 bt_auto_tuner.py 协议） */
#define LINE_KP                 135
#define LINE_KD                 50
#define LINE_KNL                0
#define LINE_KGZ                0
#define LINE_KP_MIN             40
#define LINE_KP_MAX             300
#define LINE_KD_MIN             0
#define LINE_KD_MAX             180
#define LINE_KNL_MIN            0
#define LINE_KNL_MAX            150
#define LINE_KGZ_MIN            0
#define LINE_KGZ_MAX            120
#define LINE_DEADBAND           3
#define PWM_SLEW_PER_TICK       55

/* 编码器与速度闭环 PI 参数（13线霍尔 x 1:48减速比 x 2倍频 = 1248 脉冲/圈，65mm轮约 61 脉冲/cm） */
#define ENC_TICKS_PER_REV       1248
#define ENC_TICKS_PER_CM        61
#define VEL_TARGET_AT_1000      62      /* 按实车标定：cmd=400 -> 24.8 脉冲/10ms (~40.6 cm/s) */
#define VEL_KP                  32
#define VEL_KI                  8
#define VEL_I_LIMIT             1500
#define VEL_CORR_MAX            220

/* 决赛专用里程与门限（单位：毫米 mm，与车速解耦） */
#define START_BOX_PUSH_MM       140     /* 起点蓝框内部出发直推出顶边框最小距离（兜底最大320mm） */
#define PRE_EDGE_MIN_MM         390     /* 从发车计，12/14 首弯边线约 520~540 mm */
#define PRE_EDGE_MAX_MM         630
#define PRE_ALIGN_MM            60      /* Front overhang 80 -> 50 mm; opening only, trial setting. */
#define PRE_DIAG_BRAKE_MM       15      /* 斜边 150 mm，预留刹车滑行，实车待标定 */
#define PRE_BRAKE_LEAD_MS       66      /* 12/14 四次刹车余转约 58~63 ms，外加半个控制周期 */
#define SHORTCUT_MIN_MM         550     /* 从探头确认岔口计，含 FORK_ALIGN */
#define SHORTCUT_MAX_MM         720     /* 未见对岸窄线停机，保留到三角交叉的距离 */
/* 12/16 赛道参考尺寸，单位 mm。点名按 A 道标注图，B 道只镜像方向。
 * A、B 两个字母在 AB 中表示岔口和三角交叉口。AB 已包含缺口。 */
#define TRACK_AB_MM             1470
#define TRACK_BC_MM             490
#define TRACK_CD_MM             500
#define TRACK_DB_MM             TRACK_CD_MM  /* D→B 暂按等边三角形 */
#define TRACK_BE_MM             400
#define TRACK_EF_MM             1500
#define TRACK_GH_MM             300
/* 7~9 段有虚线投影端点，作为窗口参考值，不是实线精确长度。 */
#define TRACK_A_HI_REF_MM       630
#define TRACK_B_HI_REF_MM       685
#define TRACK_A_IJ_REF_MM       925
#define TRACK_B_IJ_REF_MM       910
#define TRACK_A_JK_REF_MM       1365
#define TRACK_B_JK_REF_MM       1480
/* 图4红线从虚线延长线至斜线交点，仅用于估计最晚搜索位置。
 * K→L 未独立量，保留 CAD 的较早分岔可能。L→M 另算。 */
#define TRACK_KL_CAD_MM         750
#define TRACK_RED4_REF_MM       1180
#define TRACK_A_NO_MM           110
#define TRACK_B_NO_MM           120
#define FORK_TO_X_MIN_MM        (TRACK_AB_MM - 270)
#define FORK_TO_X_MAX_MM        (TRACK_AB_MM + 160)
#define LAND_TO_X_TIMEOUT_MS    3500u
#define TRI_CROSS_PUSH_MM       130     /* 60度三角交叉点直穿距离 */
/* 12/15 实测相邻白线中心距。LINE 从上一段直推或转向结束计，不能等满一格。
 * 12/14 首个路口特征：入口转后 175~209 mm，直角转后 118~159 mm。
 * 直穿改短推后，下一次识别预计约 325-45=280 mm。 */
#define GRID_PITCH_MM           325
#define GRID_LINE_WIDTH_MM      20
#define GRID_STEP_MIN_MM        90
#define GRID_STEP_MAX_MM        (GRID_PITCH_MM + 85) /* 349 两次在 347 mm 才见宽线 */
#define GRID_PASS_PUSH_MM       45      /* 直穿：探头越过横线即交回循线 */
#define GRID_CROSS_PUSH_MM      100     /* 仅转弯前对齐四轮旋转中心，单测 d 可调 */
/* 探头到前轴 80 mm，轴距 114 mm。按轴间中点估算，预留触发延迟和刹车滑行。
 * 35 mm 为历史编码器数据估计，需在赛场复测。短斜边和直穿路口单独处理。 */
#define SENSOR_TO_PIVOT_MM      (80 + 114 / 2)
#define TURN_ALIGN_PUSH_MM      (SENSOR_TO_PIVOT_MM - 35)
#define TURN_ALIGN_MAX_MM       120
/* 双六边形。窗口为转完后编码器增量，不是胶带长度。A 的 X 后短边
 * 量得约 360 mm，但 A12 轴心已走到 336 mm 才报角，保留后沿余量。 */
#define HEX_UP1_MIN_MM          200
#define HEX_UP1_MAX_MM          480
#define HEX_X_MIN_MM            200
#define HEX_X_MAX_MM            460
#define HEX_A_DN1_MIN_MM        140
#define HEX_A_DN1_MAX_MM        390
#define HEX_B_DN1_MIN_MM        200
#define HEX_B_DN1_MAX_MM        450
#define HEX_DN2_MIN_MM          200
#define HEX_DN2_MAX_MM          450
#define HEX_LOSS_CUT_MAX_MM      32     /* 只扣全蓝确认期间实走的距离 */
#define HEX_FIRST_DEG10         720
#define HEX_A_UP2_DEG10         790
#define HEX_B_UP2_DEG10         820
#define HEX_A_X_DEG10         (-1120)
#define HEX_B_X_DEG10         (-1190)
#define HEX_A_DN_DEG10          780
#define HEX_B_DN_DEG10          810
#define HEX_A_EXIT_DEG10       (-250)  /* 无顶边参考时使用，正常按顶边正交方向微调 */
#define HEX_B_EXIT_DEG10       (-260)
#define HEX_NO_COAST_MM          40     /* N→O 按轴心行程走，最后两趟滑行约 4 cm */
#if TRACK_A_NO_MM <= HEX_NO_COAST_MM || TRACK_B_NO_MM <= HEX_NO_COAST_MM
#error "N-O must exceed estimated braking distance"
#endif
#define SPRINT_SEEK_START_MM     60
#define SPRINT_SEEK_DEG10       120     /* 虚拟 A 道向右，B 道由统一镜像处理 */
#define SPRINT_SEEK_MAX_MM      340
#define SPRINT_SEEK_MAX_MS     1600u
#define SPRINT_LOST_MS          250u
#define FINISH_SPRINT_MIN_MM    4500    /* 底部大直道最短冲刺里程（防误判提前停） */
#define FINISH_OVER_MS          150u    /* 压过终点线后再冲 150ms 确保车体完全过线 */

/* 进弯前对齐轮轴的短推距离/时间 */
#define CORNER_ADVANCE_MS       130u
#define CORNER_ADVANCE_STEP_MS  20
#define CORNER_ADVANCE_MAX_MS   450

/* 正式发车与控制周期 */
#define FOLLOW_RUN_MAX_MS       180000u
#define RACE_CALIB_DELAY_MS     1500u   /* 按下 RESET 后先等 1.5s 让手离开稳住，再校陀螺仪 */
#define RACE_START_DELAY_MS     4000u   /* 总等待 4s 后自主发车 */
#define RACE_START_STABLE_MS    150u
#define CONTROL_PERIOD_MS       10u
#define CONTROL_MAX_DT_MS       30u

/* 到弯刹停 + 任意角度陀螺仪闭环原地转向参数（恢复四轮稳健保守配置） */
#define COAST_BEFORE_TURN_MS    110u
#define CORNER_PAUSE_MS         200u    /* 前 80ms 电子刹车 + 120ms 静止稳角度即开转 */
#define TURN_BRAKE_MS           80u
#define SETTLE_BRAKE_MS         70u
#define SETTLE_WAIT_MS          140u

/* 不停顿连续切弯备选参数（默认已切回四轮停转 STOP_PIVOT，可按 k 键切换） */
#define ARC_TURN_MAX_DEG10      1350    /* ≤ 135°（含108°/120°锐角）走连续动态切弯 */
#define ARC_SLEW_PER_TICK       160     /* 入弯快速差速建立斜率（20~30ms 到位防外抛） */
#define ARC_OUTER_SOFT_PWM      370     /* < 60° 缓折弯外轮（18°/45°） */
#define ARC_INNER_SOFT_PWM      90      /* < 60° 缓折弯内轮正转滑切 */
#define ARC_OUTER_MID_PWM       350     /* 60°~95° 中/直角弯外轮（72°/90°） */
#define ARC_INNER_MID_PWM       (-160)  /* 60°~95° 中/直角弯内轮轻反拉（小半径贴线） */
#define ARC_OUTER_SHARP_PWM     320     /* > 95° 超锐角弯外轮（108°/120°） */
#define ARC_INNER_SHARP_PWM     (-200)  /* > 95° 超锐角弯内轮紧凑急旋（不停车折返） */
#define ARC_SLOW_OUTER_PWM      290     /* 接近目标角收尾段外轮速度 */
#define ARC_SLOW_ZONE_DEG10     260     /* 剩余 26° 进入渐进收尾区 */
#define ARC_HANDOFF_PWM         270     /* 切弯完成交回循线瞬间的对称初速（消除内轮负值残留过冲） */
#define JUMP_LAND_HITS          3u      /* 对岸窄线最少连续帧数 */
#define JUMP_VERIFY_MM          24      /* 窄线还需延续一段距离，过滤短暂扫过的竖边 */
#define SETTLE_NUDGE_MAX_MS     150u

#define PIVOT_PWM               310     /* 原地转向基准，[ / ]可调 */
#define PIVOT_BRAKE_LEAD_MS     85      /* 12/8 四轮记录：刹后余角 / 刹前角速度，含采样延迟的近似 */
#define PIVOT_MIN_PWM           220
#define PIVOT_MAX_PWM           560
#define PIVOT_KICK_PWM          360     /* 前 40ms 破静摩擦 */
#define PIVOT_KICK_MS           40u
#define PIVOT_SLOW_DELTA        60
#define PIVOT_SLOW_FLOOR        240
#define PIVOT_MIN_MS            80u
#define PIVOT_TIMEOUT_MS        2000u

#define MOTOR_DIAG_MS           500u
#define NO_CLEAR_LINE_MS        15000u
#define GAP_HOLD_MS             650u
#define SYMBOL_LOCK_MS          90u

#endif
