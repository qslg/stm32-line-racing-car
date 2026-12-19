# -*- coding: utf-8 -*-
r"""
九宫格最短路径求解器、路线写入工具及早期仿真。
使用 --plan-only 只看规划结果。其余模型仅演示思路，不能预测实车成绩。
"""

import os
import re
import sys
import time
import heapq
import argparse
from pathlib import Path
from tempfile import NamedTemporaryFile
import subprocess
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches

# 设置 Windows 中文字体与负号正常显示
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

OUT_DIR = os.path.dirname(os.path.abspath(__file__))


# ==========================================
# 一、九宫格通用最短路径求解器（支持任意 3 个抽签格子）
# ==========================================
PRESETS = ((4, 6, 8), (2, 4, 8), (1, 3, 8), (3, 4, 9))
DIRS = ((1, 0), (0, 1), (-1, 0), (0, -1))
# 12/15 实测。按等距方格建模，长度沿白线中心计算。
GRID_PITCH_M = 0.325
GRID_LINE_WIDTH_M = 0.020


def cell_origin(cell_id):
    """左道从左向右进入，+r 沿右上 1→2→3，+c 沿右下 1→4→7。右道由固件镜像一次。"""
    if cell_id not in range(1, 10):
        raise ValueError("格号必须在 1～9 之间")
    return (cell_id - 1) % 3, (cell_id - 1) // 3


def cell_corners(cell_id):
    r, c = cell_origin(cell_id)
    return ((r, c), (r + 1, c), (r + 1, c + 1), (r, c + 1))


def edge(a, b):
    return tuple(sorted((a, b)))


def cell_edges(cell_id):
    corners = cell_corners(cell_id)
    return [edge(corners[i], corners[(i + 1) % 4]) for i in range(4)]


def parse_cells(text):
    if not re.fullmatch(r"[1-9](?:[\s,，-]*[1-9]){2}", text.strip()):
        raise ValueError("请输入三个不同的 1～9 格号，如 468 或 4,6,8")
    return validate_cells(tuple(map(int, re.findall(r"[1-9]", text))))


def validate_cells(cells):
    cells = tuple(cells)
    if len(cells) != 3 or len(set(cells)) != 3 or any(c not in range(1, 10) for c in cells):
        raise ValueError("必须选择三个不同的 1～9 格号")
    return cells


def _check_path(nodes):
    if not nodes or nodes[0] != (0, 0) or nodes[-1] != (3, 3):
        raise ValueError("九宫格必须从 (0,0) 进入，从 (3,3) 离开")
    for i, (a, b) in enumerate(zip(nodes, nodes[1:])):
        if not all(0 <= x <= 3 for x in b) or (b[0]-a[0], b[1]-a[1]) not in DIRS:
            raise ValueError(f"第 {i+1} 步越界或不是相邻格点")
        if i and nodes[i-1] == b:
            raise ValueError(f"第 {i+1} 步出现 180° 掉头")


def _verify_sequential_route(path_nodes, cell_order):
    """独立扫描实际走过的边。接触未完成的目标边后，必须连续四步闭合。
    相邻目标的公共边归当前一圈，绕下一格时重走，不重复计分。
    """
    _check_path(path_nodes)
    remaining = {k: set(cell_edges(k)) for k in validate_cells(cell_order)}
    edges = [edge(a, b) for a, b in zip(path_nodes, path_nodes[1:])]
    stages = [0]
    i = 0
    while i < len(edges):
        if any(edges[i] in sides for sides in remaining.values()):
            cid = cell_order[3 - len(remaining)]
            if set(edges[i:i+4]) != remaining[cid] or path_nodes[i+4] != path_nodes[i]:
                raise ValueError(f"第 {i+1} 步触及目标边后未连续绕完 {cid} 号格")
            del remaining[cid]
            stages.extend([stages[-1]] * 3)
            i += 4
        else:
            i += 1
        stages.append(3 - len(remaining))
    if remaining:
        raise ValueError(f"尚未完成的格子 {list(remaining)}")
    return stages


def solve_grid_shortest_route(target_cells=(4, 6, 8), strict_sequential=True, fixed_order=False):
    """按 (边数, 内部直角数) 搜索。进出各一次 45° 为固定开销。
    普通转移走一条边。第一次触及未完成格的边时，强制沿该格连走四边回到原点。
    只在一整圈结束后更新剩余格，途中经过出口也继续执行。
    """
    cells = validate_cells(tuple(int(c) for c in target_cells))
    if not strict_sequential:
        raise ValueError("决赛路线只支持逐格连续闭合")
    borders = {k: set(cell_edges(k)) for k in cells}
    # 同成本时按坐标和路径稳定排序，自动模式下抽签号的输入顺序不影响结果。
    initial = cells if fixed_order else tuple(sorted(cells))
    queue = [(0, 0, (0, 0), -1, initial, ((0, 0),), ())]
    settled = set()
    while queue:
        steps, turns, point, heading, remaining, path, order = heapq.heappop(queue)
        state = point, heading, remaining
        if state in settled:
            continue
        settled.add(state)
        if not remaining and point == (3, 3):
            stages = _verify_sequential_route(path, order)
            return dict(target_cells=cells, cell_order=order, path_nodes=list(path),
                        path_stages=stages, steps=steps, length_m=steps * GRID_PITCH_M, turns=turns)

        for nd, (dr, dc) in enumerate(DIRS):
            if heading != -1 and (nd - heading) % 4 == 2:
                continue
            nxt = point[0] + dr, point[1] + dc
            if not all(0 <= x <= 3 for x in nxt):
                continue
            touched = [k for k in remaining if edge(point, nxt) in borders[k]]
            # 无目标边可自由通过；遇到公共边时分别尝试以各格开圈。
            for cid in touched or [None]:
                segment, left, done, last = (nxt,), remaining, order, nd
                if cid is not None:
                    if fixed_order and cid != remaining[0]:
                        continue
                    corners = cell_corners(cid)
                    start = corners.index(point)
                    delta = corners.index(nxt) - start
                    segment = tuple(corners[(start + delta*j) % 4] for j in range(1, 5))
                    left = tuple(k for k in remaining if k != cid)
                    done = order + (cid,)
                    prev = segment[-2]
                    last = DIRS.index((point[0]-prev[0], point[1]-prev[1]))
                cost = turns + int(heading != -1 and heading != nd) + len(segment) - 1
                heapq.heappush(queue, (steps + len(segment), cost, segment[-1], last,
                                       left, path + segment, done))
    raise ValueError(f"无法按指定顺序连续绕完 {cells}，请选择自动排序")


def export_grid_plan_c_snippet(path_nodes, plan_id=1):
    """将格点路径 (0,0)->...->(3,3) 自动翻译成 CODE8_FINAL/App/final_course.c 可直接粘贴的 C 动作表"""
    _check_path(path_nodes)
    # 物理坐标角度计算：grid_xy(r, c) 中 dr=+1 指向 +45°(右上)，dc=+1 指向 -45°(右下)
    def edge_angle_deg(p0, p1):
        dr = p1[0] - p0[0]
        dc = p1[1] - p0[1]
        if dr == 1 and dc == 0:
            return 45
        if dr == 0 and dc == 1:
            return -45
        if dr == -1 and dc == 0:
            return -135
        return 135

    lines = [f"static const final_step_t GRID_PLAN_{plan_id}[] = {{"]
    cur_ang = 0  # 入左顶点 (0,0) 时水平向右 (0°)
    step_no = 1
    turn_no = 1
    for i in range(len(path_nodes) - 1):
        nxt_ang = edge_angle_deg(path_nodes[i], path_nodes[i + 1])
        # 顺时针为正(右转), 逆时针为负(左转)，注意地理角度逆时针为正，故 right_turn = cur_ang - nxt_ang
        diff = (cur_ang - nxt_ang + 180) % 360 - 180
        if diff != 0:
            tag = f"G{plan_id}_IN" if i == 0 else f"G{plan_id}_T{turn_no:02d}"
            if i > 0:
                turn_no += 1
            lines.append(f'    G_TURN({diff * 10}, "{tag}"),')
        # 仅当后续仍沿同一方向走时短推。最后一步还要对齐出口转 45°。
        straight = i + 2 < len(path_nodes) and edge_angle_deg(path_nodes[i+1], path_nodes[i+2]) == nxt_ang
        action = "G_STEP_PASS" if straight else "G_STEP_SLOW"
        lines.append(f'    {action}("G{plan_id}_S{step_no:02d}"),')
        step_no += 1
        cur_ang = nxt_ang

    # 出右顶点 (3,3) 转回水平向右 (0°)
    out_diff = (cur_ang - 0 + 180) % 360 - 180
    if out_diff != 0:
        lines.append(f'    G_TURN({out_diff * 10}, "G{plan_id}_OUT")')
    lines.append("};")
    return "\n".join(lines)


def ticket(res):
    return "".join(map(str, sorted(res["target_cells"])))


def render_plan(src, plan_id, res):
    """替换一个动作表和对应显示名，不改变其他槽位、地图、换行格式。"""
    if plan_id not in range(1, 5):
        raise ValueError("槽位必须在 1～4 之间")
    begin = f"/* GRID_PLAN_{plan_id}_BEGIN */"
    end = f"/* GRID_PLAN_{plan_id}_END */"
    name = re.compile(rf'"PLAN{plan_id}\([^"\r\n]*\)"')
    if src.count(begin) != 1 or src.count(end) != 1 or len(name.findall(src)) != 1:
        raise ValueError(f"PLAN{plan_id} 动作表标记或显示名缺失或重复，取消写入")
    order = "-".join(map(str, res["cell_order"]))
    _verify_sequential_route(res["path_nodes"], res["cell_order"])
    snippet = export_grid_plan_c_snippet(res["path_nodes"], plan_id)
    comment = (f"/* 抽签 {ticket(res)}，逐格闭合 {order}，{res['steps']} 步，"
               f"{res['turns']} 次直角转向，进出各 45 度 */")
    newline = "\r\n" if "\r\n" in src else "\n"
    start = src.index(begin) + len(begin)
    stop = src.index(end, start)
    block = ("\n" + comment + "\n" + snippet + "\n").replace("\n", newline)
    src = src[:start] + block + src[stop:]
    return name.sub(f'"PLAN{plan_id}({ticket(res)})"', src)


def _replace_file(path, data):
    with NamedTemporaryFile(dir=path.parent, delete=False) as f:
        f.write(data)
    tmp = Path(f.name)
    try:
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)


def update_plans(c_file_path, plans, build=False):
    """全部校验后一次写入。编译失败时恢复原表、下载文件和 HEX。"""
    path = Path(c_file_path).resolve()
    original = path.read_bytes()
    src = original.decode("utf-8")
    for plan_id, result in plans.items():
        src = render_plan(src, plan_id, result)
    fw_dir = path.parent.parent
    outputs = [fw_dir / "Objects_SPD1218" / ("LineCar_CODE8_FINAL." + ext) for ext in ("axf", "hex")]
    backup = {p: p.read_bytes() if p.exists() else None for p in outputs} if build else {}
    if path.read_bytes() != original:
        raise RuntimeError("动作表已被其他程序更新，请重新生成")
    _replace_file(path, src.encode("utf-8"))
    if build:
        try:
            subprocess.run(["cmd.exe", "/d", "/c", "build.bat"], cwd=fw_dir, check=True)
            if not all(p.is_file() and p.stat().st_size for p in outputs):
                raise RuntimeError("编译没有生成有效的 AXF 和 HEX")
        except BaseException:
            _replace_file(path, original)
            for output, data in backup.items():
                if data is None:
                    output.unlink(missing_ok=True)
                else:
                    _replace_file(output, data)
            raise


def apply_grid_plan_to_firmware(plan_id, cells, c_file_path, fixed_order=False):
    result = solve_grid_shortest_route(cells, fixed_order=fixed_order)
    update_plans(c_file_path, {plan_id: result})
    return result


def draw_grid_card(res, plan_id, dest):
    """同一张图核对两侧实拍编号。重复经过的边分道标步号，避免覆盖。"""
    fig, axes = plt.subplots(1, 2, figsize=(12, 6.4))
    fig.patch.set_facecolor("#f4f7fb")
    order = " → ".join(map(str, res["cell_order"]))
    fig.suptitle(f"PLAN{plan_id}    {ticket(res)}     |     {order}     ·     "
                 f"{res['steps']} 步 / {res['length_m']:.2f} m     ·     {res['turns']} 次直角转向",
                 color="#152c44", fontsize=16, y=.965)
    nodes = res["path_nodes"]
    sides = list(zip(nodes, nodes[1:]))
    visits = {}
    for i, (a, b) in enumerate(sides, 1):
        visits.setdefault(edge(a, b), []).append(i)
    for ax, mirror, title in zip(axes, (1, -1), ("左道   A_NORMAL", "右道   B_MIRROR")):
        def xy(p):
            r, c = p
            return np.array([r+c, (r-c)*mirror], dtype=float)

        ax.set_aspect("equal")
        ax.set(xlim=(-.8, 6.8), ylim=(-3.3, 3.3))
        ax.set_axis_off()
        ax.set_title(title, fontsize=13, color="#375267", pad=7)
        for cid in range(1, 10):
            on = cid in res["target_cells"]
            poly = np.array([xy(p) for p in cell_corners(cid)])
            ax.add_patch(patches.Polygon(poly, facecolor="#c0efe3" if on else "#ffffff",
                                         edgecolor="#bdcddd", linewidth=1))
            ax.text(*poly.mean(axis=0), str(cid), ha="center", va="center", fontsize=16,
                    weight="bold" if on else "normal", color="#005849" if on else "#798c9e")
        for i, (a, b) in enumerate(sides, 1):
            group = visits[edge(a, b)]
            lane = group.index(i) - (len(group)-1)/2
            lo, hi = edge(a, b)
            v = xy(hi) - xy(lo)
            shift = np.array([-v[1], v[0]]) * .28 * lane
            start, stop = xy(a) + shift, xy(b) + shift
            color = "#125da6" if len(group) == 1 or lane <= 0 else "#984408"
            ax.annotate("", xy=stop, xytext=start,
                        arrowprops=dict(arrowstyle="-|>", lw=1.7, color=color,
                                        shrinkA=1, shrinkB=1, mutation_scale=13))
            ax.text(*((start+stop)/2), str(i), fontsize=8.5, color="white",
                    ha="center", va="center", bbox=dict(boxstyle="circle,pad=.15", fc=color, ec="none"))
        for x, label in ((-.50, "入口"), (6.5, "出口")):
            ax.text(x, 0, label, ha="center", va="center", color="#152c44", fontsize=11)
    fig.text(.5, .04, f"白线中心距 {GRID_PITCH_M*100:g} cm，线宽 {GRID_LINE_WIDTH_M*100:g} cm。"
             "大号数字为格号，圆点为步号。重复边分开标注，走完最后一步再出格。",
             ha="center", color="#375267", fontsize=10)
    fig.subplots_adjust(left=.015, right=.985, top=.86, bottom=.09, wspace=.025)
    fig.savefig(dest, dpi=160)
    plt.close(fig)


def build_hybrid_hex_pair(x_cross, y_cross, l5=0.50):
    """
    严格依据 CAD 工程图 + 现场实拍图构造上下两个同向“半正六边形(120°) + 半正五边形(108°)”拼接不规则六边形：
      - 右侧两条 50.00cm 斜边在右尖角夹角 108°（半正五边形），底部/顶部汇交于 X 交叉点（夹角 114° = 60° + 54°）
      - 左侧为同高度半正六边形（两个 120° 钝角 + 左侧垂直边），上下两个图形完全相同、朝向一致
    """
    deg36 = np.deg2rad(36.0)
    deg108 = np.deg2rad(108.0)
    deg30 = np.deg2rad(30.0)

    v_X = (float(x_cross), float(y_cross))
    v_R_up = (v_X[0] + l5 * np.cos(deg36), v_X[1] + l5 * np.sin(deg36))
    v_T2 = (v_R_up[0] + l5 * np.cos(deg108), v_R_up[1] + l5 * np.sin(deg108))
    h_hex = v_T2[1] - v_X[1]  # ≈ 0.76942 m
    l6 = 0.5 * h_hex          # ≈ 0.38471 m

    v_T1 = (v_X[0], v_T2[1])
    v_TL_up = (v_X[0] - l6 * np.cos(deg30), v_T2[1] - l6 * np.sin(deg30))
    v_BL_up = (v_TL_up[0], v_TL_up[1] - l6)

    upper_hex = [v_T1, v_T2, v_R_up, v_X, v_BL_up, v_TL_up]

    def mirror_y(pt):
        return (pt[0], 2.0 * v_X[1] - pt[1])

    v_R_dn = mirror_y(v_R_up)
    v_B2 = mirror_y(v_T2)
    v_B1 = mirror_y(v_T1)
    v_BL_dn = mirror_y(v_TL_up)
    v_TL_dn = mirror_y(v_BL_up)

    lower_hex = [v_X, v_R_dn, v_B2, v_B1, v_BL_dn, v_TL_dn]
    return {
        "upper_hex": upper_hex,
        "lower_hex": lower_hex,
        "v_X": v_X,
        "v_T1": v_T1,
        "v_T2": v_T2,
        "v_R_up": v_R_up,
        "v_R_dn": v_R_dn,
        "v_B1": v_B1,
        "v_B2": v_B2,
        "h_hex": h_hex,
        "l6": l6,
    }


# ==========================================
# 二、构建决赛完整赛道几何（单位：米）
# ==========================================
def build_final_track_geometry(grid_route_nodes):
    """
    返回决赛赛道全部静态绘制元素 + 两条对比行驶中心线轨迹：
      - track_A_pts: 绕行路线（走下方 U 弯实线 + 绕半六左半边，不走离线捷径）
      - track_B_pts: 直跨路线（顶部 0.60m 唯一离线直飞捷径 + 逐格最短九宫格 + 双“半六半五”右半72°顺滑过X）
    """
    # 1. 起点框（0.30 x 0.40m，中心在 (0, 0)）
    start_box = (-0.15, -0.20, 0.30, 0.40)

    # 2. 前段引线（从框顶中心 (0, 0.20) 出发）
    #    向上约 0.394m -> 45°右上斜边 0.15m -> 水平 0.20m
    p0 = (0.0, 0.20)
    p1 = (0.0, 0.70 - 0.15 * np.sin(np.pi / 4))
    p2 = (0.15 * np.cos(np.pi / 4), 0.70)
    p3 = (p2[0] + 0.20, 0.70)  # 三选一岔口起点 (0.306, 0.70)

    # 3. 三选一岔口（0.60 x 0.60m）
    p_fork_end = (p3[0] + 0.60, 0.70)  # (0.906, 0.70)
    u_bend = [p3, (p3[0], 0.10), (p_fork_end[0], 0.10), p_fork_end]
    mid_dashed = [(p3[0], 0.40), (p_fork_end[0], 0.40)]
    top_shortcut = [p3, p_fork_end]  # 顶部唯一允许离线直线飞跃的 0.60m 空白区

    # 4. 0.30m 直道 + 60° 交叉等边三角形环（边长 0.50m）
    p_tri_cross = (p_fork_end[0] + 0.30, 0.70)       # (1.206, 0.70)
    p_tri_right = (p_tri_cross[0] + 0.50, 0.70)      # (1.706, 0.70)
    p_tri_top = (p_tri_cross[0] + 0.25, 0.70 + 0.50 * np.sin(np.pi / 3))  # (1.456, 1.133)
    ext_len = 0.22
    p_tri_exit = (
        p_tri_cross[0] - ext_len * np.cos(np.pi / 3),
        p_tri_cross[1] - ext_len * np.sin(np.pi / 3),
    )  # 约 (1.096, 0.509)

    # 5. 1.50m 横直道 -> 九宫格左顶点
    p_grid_left = (p_tri_exit[0] + 1.50, p_tri_exit[1])  # 约 (2.596, 0.509)
    step = GRID_PITCH_M / np.sqrt(2)

    def grid_xy(r, c):
        return (p_grid_left[0] + (r + c) * step, p_grid_left[1] + (r - c) * step)

    p_grid_right = grid_xy(3, 3)

    grid_segments = []
    for r in range(4):
        for c in range(4):
            if r < 3:
                grid_segments.append((grid_xy(r, c), grid_xy(r + 1, c)))
            if c < 3:
                grid_segments.append((grid_xy(r, c), grid_xy(r, c + 1)))

    grid_path_xy = [grid_xy(r, c) for (r, c) in grid_route_nodes]

    # 6. 平行虚线干扰 U 弯段
    #    右走 0.30m -> 向下 0.80m -> 右走 0.70m -> 向上 1.40m -> 右走 0.75m
    p_u1 = (p_grid_right[0] + 0.30, p_grid_right[1])
    p_u2 = (p_u1[0], p_u1[1] - 0.80)        # y ≈ -0.291
    p_u3 = (p_u2[0] + 0.70, p_u2[1])
    p_u4 = (p_u3[0], p_u3[1] + 1.40)        # y ≈ +1.109
    p_u5 = (p_u4[0] + 0.75, p_u4[1])

    dashed_interferences = [
        [(p_u1[0] - 0.08, p_u1[1] - 0.06), (p_u2[0] - 0.08, p_u2[1] - 0.06)],
        [(p_u2[0] - 0.08, p_u2[1] - 0.06), (p_u3[0] + 0.06, p_u3[1] - 0.06)],
    ]

    # 7. 上下两个同向“半正六边形(120°) + 半正五边形(108°)”拼接不规则六边形
    #    p_u5 直接水平接入上六边形顶边左端 v_T1；X 交叉点在 y = p_u5[1] - h_hex
    h_hex_est = 0.50 * (np.sin(np.deg2rad(36.0)) + np.sin(np.deg2rad(108.0)))  # 0.76942m
    hex_pair = build_hybrid_hex_pair(x_cross=p_u5[0], y_cross=p_u5[1] - h_hex_est, l5=0.50)
    upper_hex = hex_pair["upper_hex"]
    lower_hex = hex_pair["lower_hex"]
    v_X = hex_pair["v_X"]
    v_T1 = hex_pair["v_T1"]
    v_T2 = hex_pair["v_T2"]
    v_R_up = hex_pair["v_R_up"]
    v_R_dn = hex_pair["v_R_dn"]
    v_B1 = hex_pair["v_B1"]
    v_B2 = hex_pair["v_B2"]

    # 底部超长冲刺直道（y_bottom = -0.30m，起点框下 10cm 处终点，CAD 右下角有 ~13-15cm 衔接段）
    y_bottom = -0.30
    p_bottom_corner = (v_B1[0], y_bottom)
    p_finish = (0.0, y_bottom)

    # 8. 组装方案 A（保守走左半+U弯）与方案 B（60cm捷径 + 逐格最短九宫格 + 双六边形右侧72°→108°→72°最短无锐角路径）
    common_tail = [
        p_u1, p_u2, p_u3, p_u4, v_T1,
        upper_hex[5], upper_hex[4], v_X,
        lower_hex[5], lower_hex[4], v_B1, p_bottom_corner, p_finish,
    ]
    hex_fast_tail = [
        p_u1, p_u2, p_u3, p_u4, v_T1, v_T2,
        v_R_up, v_X, v_R_dn, v_B2, v_B1, p_bottom_corner, p_finish,
    ]

    track_A_pts = (
        [p0, p1, p2, p3]
        + u_bend[1:]
        + [p_tri_cross, p_tri_right, p_tri_top, p_tri_cross, p_tri_exit]
        + grid_path_xy
        + common_tail
    )

    track_B_pts = (
        [p0, p1, p2, p3, p_fork_end]
        + [p_tri_cross, p_tri_right, p_tri_top, p_tri_cross, p_tri_exit]
        + grid_path_xy
        + hex_fast_tail
    )

    return {
        "start_box": start_box,
        "lead_in": [p0, p1, p2, p3],
        "u_bend": u_bend,
        "mid_dashed": mid_dashed,
        "top_shortcut": top_shortcut,
        "tri_ring": [p_fork_end, p_tri_cross, p_tri_right, p_tri_top, p_tri_cross, p_tri_exit],
        "lead_to_grid": [p_tri_exit, p_grid_left],
        "grid_segments": grid_segments,
        "grid_xy": grid_xy,
        "grid_path_xy": grid_path_xy,
        "u_interference_main": [p_grid_right, p_u1, p_u2, p_u3, p_u4, v_T1],
        "dashed_interferences": dashed_interferences,
        "upper_hex": upper_hex,
        "lower_hex": lower_hex,
        "hex_fast_path": [v_T1, v_T2, v_R_up, v_X, v_R_dn, v_B2, v_B1],
        "hex_pair": hex_pair,
        "bottom_straight": [v_B1, p_bottom_corner, p_finish],
        "p_finish": p_finish,
        "track_A_pts": track_A_pts,
        "track_B_pts": track_B_pts,
    }


def polyline_length(pts):
    arr = np.asarray(pts, dtype=np.float64)
    return float(np.sum(np.hypot(np.diff(arr[:, 0]), np.diff(arr[:, 1]))))


# ==========================================
# 三、决赛赛道分段竞速物理仿真 + 贝叶斯参数优化
# ==========================================
def sample_polyline_with_speed(pts, ds=0.01):
    """把多段折线均匀重采样成间距 1cm 的路径点，并标记每段是否为可冲刺直道/急弯"""
    dense_x, dense_y, is_long_straight, is_corner = [], [], [], []
    arr = np.asarray(pts, dtype=np.float64)
    for i in range(len(arr) - 1):
        x0, y0 = arr[i]
        x1, y1 = arr[i + 1]
        seg_len = float(np.hypot(x1 - x0, y1 - y0))
        if seg_len < 1e-6:
            continue
        n = max(1, int(round(seg_len / ds)))
        ts = np.linspace(0.0, 1.0, n, endpoint=False)
        for t in ts:
            dense_x.append(x0 + t * (x1 - x0))
            dense_y.append(y0 + t * (y1 - y0))
            # 超过 2.5m 的最底端直道或 1.5m 直道视为高速冲刺段
            is_long_straight.append(seg_len >= 1.45)
            # 距离拐点 0.12m 内视为需要稳妥过弯区
            dist_to_end = min(t * seg_len, (1.0 - t) * seg_len)
            is_corner.append(dist_to_end <= 0.14)
    dense_x.append(arr[-1, 0])
    dense_y.append(arr[-1, 1])
    is_long_straight.append(True)
    is_corner.append(False)
    return (
        np.array(dense_x),
        np.array(dense_y),
        np.array(is_long_straight, dtype=bool),
        np.array(is_corner, dtype=bool),
    )


def simulate_final_race(pts, kp, kd, knl, kgz, base_pwm, sprint_pwm, seed=42):
    """
    融合真机物理指纹（75ms 电机滞后、偏航漂移、PWM->m/s 标定关系）跑完整条决赛赛道：
      - 根据赛道拐角与长直道自动映射实际物理速度（含冲刺档）
      - 记录总完赛时间 (s)、实时速度曲线、横向跟踪误差 RMSE (cm)
    """
    rng = np.random.default_rng(seed)
    px, py, is_straight, is_corner = sample_polyline_with_speed(pts, ds=0.01)

    # 切线角与曲率冲击估算
    tx = np.gradient(px)
    ty = np.gradient(py)
    yaw_ref = np.unwrap(np.arctan2(ty, tx))
    dyaw = np.abs(np.gradient(yaw_ref))  # 局部转向剧烈程度

    dt = 0.01
    # PWM 到实测速度映射（依据真机日志：PWM=400 约 0.51 m/s，PWM=620 约 0.92 m/s）
    def pwm_to_speed(pwm_val):
        return 0.25 + (pwm_val - 260.0) * 0.00185

    v_cruise = pwm_to_speed(base_pwm)
    v_sprint = pwm_to_speed(sprint_pwm)

    # 状态初始化（带横向偏差小扰动，模拟实车真实循迹动力学）
    s_idx = 0.0
    n_pts = len(px) - 1
    e_lat = 0.0
    prev_e = 0.0
    gz = 0.0
    bias_omega = 0.38  # 注入真机体检出来的系统性偏航倾向 (rad/s)

    times, speeds, errors_cm = [], [], []
    t_cur = 0.0

    while s_idx < n_pts and t_cur < 60.0:
        idx = min(int(s_idx), n_pts - 1)
        # 目标速度：底部超长直道用冲刺 PWM，急弯前降速防飞
        if is_straight[idx] and not is_corner[idx]:
            v_target = v_sprint
        elif is_corner[idx]:
            v_target = min(v_cruise, 0.55)
        else:
            v_target = v_cruise

        # 局部弯道离心干扰（纯转弯处产生横向摆动激励）
        curv_disturb = float(dyaw[idx]) * (v_target ** 2) * 14.0
        # 控制器：经典 PD + 急弯非线性 Knl + 陀螺仪阻尼 Kgz
        derr = (e_lat - prev_e) / dt
        prev_e = e_lat
        p_norm = np.clip(e_lat / 0.09 * 70.0, -70.0, 70.0)
        dp_norm = np.clip(derr * 0.5, -50.0, 50.0)

        corr = (
            (p_norm * kp + dp_norm * kd) / 70.0
            + (p_norm * abs(p_norm) * knl) / 4900.0
            - (gz * 57.3 * 0.25 * kgz) / 200.0
        )
        corr = float(np.clip(corr, -155.0, 155.0))

        # 电机 75ms 一阶滞后 + 真机偏航 + 传感器轻微噪声
        u_omega = -corr * 0.042 + bias_omega
        gz = gz + (dt / 0.075) * (u_omega - gz)
        e_lat = e_lat + (gz * 0.16 + curv_disturb * 0.08 + rng.normal(0.0, 0.0012)) * dt
        e_lat = float(np.clip(e_lat, -0.095, 0.095))

        # 向前推进弧长
        s_idx += (v_target * dt) / 0.01
        t_cur += dt

        times.append(t_cur)
        speeds.append(v_target)
        errors_cm.append(e_lat * 100.0)

    rmse_cm = float(np.sqrt(np.mean(np.square(errors_cm))))
    return {
        "total_time_s": round(t_cur, 2),
        "rmse_cm": round(rmse_cm, 2),
        "max_err_cm": round(float(np.max(np.abs(errors_cm))), 2),
        "times": np.array(times),
        "speeds": np.array(speeds),
        "errors_cm": np.array(errors_cm),
        "length_m": polyline_length(pts),
    }


def optimize_final_params(pts_B):
    """在早期仿真路线 B 上做 20 趟贝叶斯参数寻优（寻找兼顾高速与贴线稳定的最优 5 参数）"""
    from bt_auto_tuner import BayesianTuner

    tuner = BayesianTuner(tune_base=True, seed=2026)
    scores = []
    for trial in range(1, 21):
        cand = tuner.suggest_next()
        sim_res = simulate_final_race(
            pts_B,
            kp=cand["kp"],
            kd=cand["kd"],
            knl=cand["knl"],
            kgz=cand["kgz"],
            base_pwm=cand["base"],
            sprint_pwm=620,
            seed=100 + trial,
        )
        # 目标分：完赛时间越短越好 + 横向 RMSE 越小越好（保持正分直观显示）
        score = 220.0 - sim_res["total_time_s"] * 3.2 - sim_res["rmse_cm"] * 6.5
        tuner.add_observation(cand, score)
        scores.append(score)

    best_p, best_s = tuner.get_best()
    return best_p, scores


# ==========================================
# 四、绘制蓝底白线 决赛战略蓝图 + 竞速对比图
# ==========================================
def draw_blueprint(geom, grid_res):
    fig, ax = plt.subplots(figsize=(15.5, 6.8), dpi=160)
    # 还原真实赛场“蓝底白线”视觉
    ax.set_facecolor("#0B4C8C")
    fig.patch.set_facecolor("#F5F7FA")

    def plot_seg(pts, color="white", lw=2.3, ls="-", alpha=1.0, label=None, zorder=3):
        arr = np.asarray(pts)
        ax.plot(arr[:, 0], arr[:, 1], color=color, linewidth=lw, linestyle=ls, alpha=alpha, label=label, zorder=zorder)

    # 1. 起点蓝底白框（不可压线，框内静止 4s 后自主发车）
    sx, sy, sw, sh = geom["start_box"]
    ax.add_patch(patches.Rectangle((sx, sy), sw, sh, linewidth=2.5, edgecolor="white", facecolor="#1363B0", zorder=2))
    ax.text(0.0, 0.0, "起点\n30×40", color="white", fontsize=7.6, ha="center", va="center", fontweight="bold", zorder=4)
    ax.text(-0.20, 0.0, "框内静止\n不压线发车", color="#CFE8FF", fontsize=7.0, ha="right", va="center", zorder=4)

    # 2. 前段引线与三选一岔口
    plot_seg(geom["lead_in"], color="white", lw=2.5)
    plot_seg(geom["u_bend"], color="white", lw=2.2, label="常规实线轨道 (白色胶带)")
    plot_seg(geom["mid_dashed"], color="#B0D4FF", lw=1.8, ls="--", label="虚线 / 平行干扰虚线")
    plot_seg(geom["top_shortcut"], color="#FFD166", lw=3.0, ls=":", zorder=5,
             label="★ 顶部 60cm 空白飞跃区 (唯一允许离线，可用 j 键切 U 弯)")

    # 3. 60° 等边三角形环与引线
    plot_seg(geom["tri_ring"], color="white", lw=2.4)
    plot_seg(geom["lead_to_grid"], color="white", lw=2.4)

    # 4. 斜置九宫格 24 条边 + 1~9 格号 + 严格逐格完走路径高亮
    for a, b in geom["grid_segments"]:
        # 用米坐标画胶带，保证带宽不随图纸缩放比例改变。
        along = (np.asarray(b) - a) * (GRID_LINE_WIDTH_M / (2 * GRID_PITCH_M))
        across = np.array([-along[1], along[0]])
        ends = [a-along-across, a-along+across, b+along+across, b+along-across]
        ax.add_patch(patches.Polygon(ends, facecolor="white", edgecolor="none", zorder=2))

    for idx_c, cid in enumerate(grid_res["cell_order"], start=1):
        r0, c0 = cell_origin(cid)
        poly_pts = [geom["grid_xy"](*p) for p in cell_corners(cid)]
        ax.add_patch(patches.Polygon(poly_pts, closed=True, facecolor="#FFD166", alpha=0.25, edgecolor="none", zorder=1))
        cx, cy = geom["grid_xy"](r0 + 0.5, c0 + 0.5)
        ax.text(cx, cy - 0.10, f"第{idx_c}格", color="#FFE066", fontsize=7.0, ha="center", va="center", zorder=4)

    for cid in range(1, 10):
        r0, c0 = cell_origin(cid)
        cx, cy = geom["grid_xy"](r0 + 0.5, c0 + 0.5)
        is_tgt = cid in grid_res["target_cells"]
        ax.text(cx, cy + (0.04 if is_tgt else 0.0), str(cid),
                color="#FFE066" if is_tgt else "#CFE8FF",
                fontsize=9.5 if is_tgt else 7.5,
                fontweight="bold" if is_tgt else "normal",
                ha="center", va="center", zorder=4)

    order_txt = "-".join(str(c) for c in grid_res["cell_order"])
    plot_seg(geom["grid_path_xy"], color="#00F5D4", lw=2.5, ls="-", zorder=5,
             label=f"九宫格逐格绕行 {order_txt} ({grid_res['length_m']:.2f}m / {grid_res['steps']}步)")

    # 5. 平行虚线干扰 U 弯 + 上下两个同向“半六半五”拼接六边形 + 底部冲刺大直道
    plot_seg(geom["u_interference_main"], color="white", lw=2.4)
    for dseg in geom["dashed_interferences"]:
        plot_seg(dseg, color="#B0D4FF", lw=1.6, ls="--")

    plot_seg(geom["upper_hex"] + [geom["upper_hex"][0]], color="white", lw=2.4)
    plot_seg(geom["lower_hex"] + [geom["lower_hex"][0]], color="white", lw=2.4)
    plot_seg(geom["hex_fast_path"], color="#6BFF95", lw=2.6, ls="-", zorder=5,
             label="双六边形最优路线 (72°→72°→左108°过X→72°→72°)")
    plot_seg(geom["bottom_straight"], color="#FF5964", lw=3.0, zorder=4,
             label=f"★ 底部冲刺直道 (图上约 {polyline_length(geom['bottom_straight'][-2:]):.2f}m)")

    # 标注双六边形关键节点与几何角度
    hp = geom["hex_pair"]
    vx, vy = hp["v_X"]
    ax.scatter([vx], [vy], color="#FFD166", s=55, zorder=6)
    ax.text(vx - 0.08, vy, "X口\n114°", color="#FFD166", fontsize=7.5, ha="right", va="center", fontweight="bold")
    ax.text(hp["v_R_up"][0] + 0.06, hp["v_R_up"][1], "108°\n(边长50cm)", color="#D8ECFF", fontsize=7.2, ha="left", va="center")
    ax.text(hp["upper_hex"][5][0] - 0.06, (hp["upper_hex"][5][1] + hp["upper_hex"][4][1]) * 0.5,
            "左半正六\n120°", color="#D8ECFF", fontsize=7.2, ha="right", va="center")
    ax.text(hp["v_R_dn"][0] + 0.06, hp["v_R_dn"][1], "108°\n(同向同形)", color="#D8ECFF", fontsize=7.2, ha="left", va="center")

    # 终点标记
    fx, fy = geom["p_finish"]
    ax.scatter([fx], [fy], color="#FF5964", s=140, marker="*", zorder=6)
    ax.text(fx + 0.08, fy - 0.16, "终点线 (框下10cm：经过全部要素后越线即完赛)", color="#FFE3E6", fontsize=8.2, ha="left", fontweight="bold")

    # 关键关卡中文标注
    ax.text(0.60, 0.84, "① 三选一岔口\n顶部60cm空白可直飞\n(或按 j 切下方U弯)", color="#FFD166", fontsize=7.6, ha="center", fontweight="bold")
    ax.text(1.48, 1.25, "② 60°等边三角环\n(边长50cm)", color="white", fontsize=8.0, ha="center")
    ax.text(geom["grid_xy"](1.5, 1.5)[0], 1.42,
            f"③ 九宫格 3×3    白线中心距 {GRID_PITCH_M*100:g} cm\n"
            f"线宽 {GRID_LINE_WIDTH_M*100:g} cm    外缘约 {(3*GRID_PITCH_M+GRID_LINE_WIDTH_M)*100:g} cm",
            color="#00F5D4", fontsize=8.3, ha="center", fontweight="bold")
    ax.text(geom["u_interference_main"][1][0] + .35, -0.50, "④ 平行虚线干扰段\n(80×70×140cm)", color="#B0D4FF", fontsize=7.8, ha="center")
    ax.text(6.15, 1.24, "⑤ 双“半六(120°)+半五(108°)”拼接六边形\n上下同形同向，走右半无锐角最快出直道", color="#6BFF95", fontsize=8.0, ha="center", fontweight="bold")

    ax.axhline(-0.58, color="#6EA8FE", linestyle=":", linewidth=1.2, alpha=0.7)
    ax.text(3.35, -0.71, "▲ A赛道CAD示意还原 | 现场并行另一侧为【左右镜像 B 赛道】— CODE8_FINAL 按 m 键（或黑框输 final_B）自动镜像切换！",
            color="#D8ECFF", fontsize=8.3, ha="center")

    ax.set_xlim(-0.75, 7.35)
    ax.set_ylim(-1.26, 1.68)
    ax.set_aspect("equal")
    ax.set_title("2026 智能小车决赛赛道 示意战略蓝图（旧版几何模型 | 逐格九宫格 + 双“半六半五”拼接六边形）",
                 fontsize=12.0, fontweight="bold", pad=10)
    ax.set_xlabel("赛道横向尺度 X (米)", fontsize=9.5)
    ax.set_ylabel("赛道纵向尺度 Y (米)", fontsize=9.5)
    ax.legend(loc="lower center", bbox_to_anchor=(0.50, 0.015), ncol=3, fontsize=7.5, framealpha=0.95)

    plt.tight_layout()
    out_path = os.path.join(OUT_DIR, "final_track_blueprint.png")
    plt.savefig(out_path)
    plt.close(fig)
    return out_path


def draw_sim_comparison(scores, res_A, res_B, best_p):
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.7), dpi=140)

    # 图 1：贝叶斯优化在决赛赛道上的进化曲线
    trials = np.arange(1, len(scores) + 1)
    best_curve = np.maximum.accumulate(scores)
    axes[0].plot(trials, scores, "o--", color="#1f77b4", alpha=0.8, label="单趟实测得分")
    axes[0].plot(trials, best_curve, "-", color="#d62728", linewidth=2.3, label="最优策略进化线")
    axes[0].set_title("决赛赛道贝叶斯优化寻优过程（20趟）")
    axes[0].set_xlabel("仿真调参趟数 (Trial)")
    axes[0].set_ylabel("综合竞速得分")
    axes[0].legend(loc="lower right", fontsize=8.5)
    axes[0].grid(True, linestyle="--", alpha=0.35)

    # 图 2：整圈实时速度对比（展示长直道冲刺与省时效果）
    axes[1].plot(res_A["times"], res_A["speeds"], color="#ff7f0e", linestyle="--", linewidth=2.0,
                 label=f"方案A 绕行 ({res_A['total_time_s']:.2f}s)")
    axes[1].plot(res_B["times"], res_B["speeds"], color="#d62728", linewidth=2.0,
                 label=f"方案B 捷径+ML+冲刺 ({res_B['total_time_s']:.2f}s)")
    axes[1].set_title("全赛程实时速度曲线对比")
    axes[1].set_xlabel("比赛时间 (s)")
    axes[1].set_ylabel("小车速度 (m/s)")
    axes[1].legend(loc="upper left", fontsize=8.5)
    axes[1].grid(True, linestyle="--", alpha=0.35)

    # 图 3：完赛总时间与循迹误差柱状 PK
    metrics = ["总路程 (m)", "完赛时间 (s)", "循迹误差 RMSE (cm)"]
    vals_A = [res_A["length_m"], res_A["total_time_s"], res_A["rmse_cm"]]
    vals_B = [res_B["length_m"], res_B["total_time_s"], res_B["rmse_cm"]]
    x = np.arange(len(metrics))
    w = 0.35
    b1 = axes[2].bar(x - w / 2, vals_A, width=w, color="#ff7f0e", label="方案A：绕行模型")
    b2 = axes[2].bar(x + w / 2, vals_B, width=w, color="#2ca02c", label="方案B：直跨模型")
    for rect in b1:
        h = rect.get_height()
        axes[2].text(rect.get_x() + rect.get_width() / 2, h + 0.3, f"{h:.2f}", ha="center", fontsize=8)
    for rect in b2:
        h = rect.get_height()
        axes[2].text(rect.get_x() + rect.get_width() / 2, h + 0.3, f"{h:.2f}", ha="center", fontsize=8)
    axes[2].set_xticks(x)
    axes[2].set_xticklabels(metrics, fontsize=8.5)
    axes[2].set_title(
        f"整圈 PK：快了 {res_A['total_time_s'] - res_B['total_time_s']:.2f} 秒"
        f"（推荐 Kp={best_p['kp']} Knl={best_p['knl']} Kgz={best_p['kgz']}）",
        fontsize=9.5,
    )
    axes[2].legend(loc="upper left", fontsize=8)
    axes[2].grid(True, axis="y", linestyle="--", alpha=0.35)

    plt.tight_layout()
    out_path = os.path.join(OUT_DIR, "final_ml_race_sim.png")
    plt.savefig(out_path)
    plt.close(fig)
    return out_path


def main():
    parser = argparse.ArgumentParser(description="决赛九宫格求解、写入路线与整圈仿真")
    parser.add_argument("--cells", help="三个不同格号，默认 468")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--apply-plan", type=int, choices=range(1, 5), help="写入槽位 1～4")
    action.add_argument("--restore-presets", action="store_true", help="恢复四组抽签题")
    action.add_argument("--interactive", action="store_true", help="现场输入抽签号和槽位")
    parser.add_argument("--fixed-order", action="store_true", help="强制按输入顺序逐格完走")
    parser.add_argument("--build", action="store_true", help="写入后调用 Keil 编译")
    parser.add_argument("--plan-only", action="store_true", help="只输出路线，不写文件、不编译、不仿真")
    args = parser.parse_args()
    if args.plan_only and (args.apply_plan or args.restore_presets or args.interactive or args.build):
        parser.error("--plan-only 不能与写入、交互或编译选项一起使用")
    if args.interactive:
        print("预置槽位  1=468   2=248   3=138   4=349")
        raw = input("抽签格号（如 468 或 4,6,8，输入 R 恢复四组预置，直接回车取消） ").strip()
        if not raw:
            print("已取消。")
            return 1
        if raw.upper() == "R":
            args.restore_presets = True
        else:
            args.cells = raw
            parse_cells(raw)
            slot = input("替换哪个槽位（1～4，默认 1） ").strip() or "1"
            if slot not in ("1", "2", "3", "4"):
                raise ValueError("槽位只能是 1、2、3 或 4")
            args.apply_plan = int(slot)
            choice = input("按输入顺序强制绕格？（y 强制，默认回车自动优化） ").strip().lower()
            if choice not in ("", "n", "y"):
                raise ValueError("请按回车或输入 y / n")
            args.fixed_order = choice == "y"
    if args.restore_presets and (args.cells is not None or args.fixed_order):
        parser.error("--restore-presets 不接受自定义格号或固定顺序")
    cells = parse_cells(args.cells if args.cells is not None else "468")
    if args.restore_presets or args.apply_plan:
        c_path = Path(OUT_DIR).parent / "CODE8_FINAL" / "App" / "final_course.c"
        tasks = dict(enumerate(PRESETS, 1)) if args.restore_presets else {args.apply_plan: cells}
        plans = {i: solve_grid_shortest_route(t, fixed_order=args.fixed_order) for i, t in tasks.items()}
        for i, res in plans.items():
            order = " → ".join(map(str, res["cell_order"]))
            print(f"PLAN{i}({ticket(res)})  绕行 {order}  {res['steps']} 步  "
                  f"{res['length_m']:.2f} m  {res['turns']} 次直角转向  无掉头", flush=True)
            card = Path(OUT_DIR) / f"grid_plan{i}_{ticket(res)}.png"
            draw_grid_card(res, i, card)
            print(f"左右道核对图  {card}", flush=True)
        update_plans(c_path, plans, build=args.build)
        if args.build:
            print("编译通过。用 Keil 下载后，按 p 选槽，输入 !q 核对 GRID 与 TRACK。")
        else:
            print("动作表已更新，尚未编译。")
        return 0
    if args.build:
        parser.error("--build 必须与写入槽位或恢复预置配合使用")

    t0 = time.time()
    print("=== 第一步：九宫格连续闭合最短路径求解 ===")
    grid_res = solve_grid_shortest_route(cells, strict_sequential=True, fixed_order=args.fixed_order)
    print(f"目标格子：{grid_res['target_cells']}（本次绕行顺序：{grid_res['cell_order']}）")
    print(f"总步数：{grid_res['steps']} 步（每格边 {GRID_PITCH_M:g} m，路线长度 {grid_res['length_m']:.2f} 米，含 {grid_res['turns']} 次直角转向）")
    print(f"格点轨迹：{' -> '.join(str(p) for p in grid_res['path_nodes'])}")
    if args.plan_only:
        return 0
    print("\n[可一键粘贴到 CODE8_FINAL/App/final_course.c 的 C 语言动作序列]")
    print(export_grid_plan_c_snippet(grid_res["path_nodes"], plan_id=1))

    for idx_p, sample_cells in enumerate(PRESETS[1:], start=2):
        alt = solve_grid_shortest_route(sample_cells, strict_sequential=True)
        print(f"  [PLAN{idx_p} 预演] 抽中 {sample_cells}（顺序 {alt['cell_order']}）=> 最短 {alt['steps']} 步 / {alt['length_m']:.2f} 米 / {alt['turns']} 次转向")

    print("\n=== 第二步：构建示意决赛赛道并开展整圈仿真对比 ===")
    geom = build_final_track_geometry(grid_res["path_nodes"])

    res_A = simulate_final_race(geom["track_A_pts"], kp=135, kd=50, knl=0, kgz=0, base_pwm=400, sprint_pwm=400)

    best_p, scores = optimize_final_params(geom["track_B_pts"])
    res_B = simulate_final_race(
        geom["track_B_pts"],
        kp=best_p["kp"],
        kd=best_p["kd"],
        knl=best_p["knl"],
        kgz=best_p["kgz"],
        base_pwm=best_p["base"],
        sprint_pwm=620,
    )

    print(f"\n【早期仿真对比，仅作演示。A、B 是策略代号，不能推算两条实际车道的成绩。】")
    print(f"  方案 A（绕行模型）：总长 {res_A['length_m']:.2f}m | 完赛 {res_A['total_time_s']:.2f}s | RMSE = {res_A['rmse_cm']:.2f} cm")
    print(f"  方案 B（直跨模型）：总长 {res_B['length_m']:.2f}m | 完赛 {res_B['total_time_s']:.2f}s | RMSE = {res_B['rmse_cm']:.2f} cm")
    print(f"  => 模型用时差 A − B 为 {res_A['total_time_s'] - res_B['total_time_s']:.2f} 秒（相对 A {100.0 * (res_A['total_time_s'] - res_B['total_time_s']) / res_A['total_time_s']:.1f}%）！")
    print(f"  => 本次模型中的候选参数：Kp={best_p['kp']} Kd={best_p['kd']} Knl={best_p['knl']} Kgz={best_p['kgz']} Base={best_p['base']}")

    bp_img = draw_blueprint(geom, grid_res)
    sim_img = draw_sim_comparison(scores, res_A, res_B, best_p)
    print(f"\n决赛赛道 示意蓝图已保存：{bp_img}")
    print(f"竞速仿真对比图已保存：{sim_img}")
    print(f"总运行耗时：{time.time() - t0:.2f} 秒")


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, RuntimeError, OSError, subprocess.CalledProcessError, EOFError) as exc:
        sys.exit(f"生成失败，勿下载。{exc}")
