# -*- coding: utf-8 -*-
r"""
STM32 小车蓝牙在线机器学习自动调参器（贝叶斯优化 GP + EI）
配套固件：CODE8_FINAL（模式 5 的提速开关需要 SPD=1218，支持 !F0 / !F1 / !F2）

核心用法：
  1. 真机试车模式：python bt_auto_tuner.py
  2. 离线演示自检：python bt_auto_tuner.py --demo
"""

import os
import re
import sys
import json
import time
import argparse
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

# 设置 Windows 中文字体与负号正常显示
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False

OUT_DIR = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(OUT_DIR, "logs")

# 5 维可调参数名与安全搜索边界（与固件 control_config.h 严格对齐）
PARAM_SPECS = [
    ("kp", "比例 Kp", 70, 240, 135),
    ("kd", "微分 Kd", 15, 130, 50),
    ("knl", "急弯非线性 Knl", 0, 110, 0),
    ("kgz", "陀螺仪阻尼 Kgz", 0, 90, 0),
    ("base", "巡航基础 PWM", 360, 480, 400),
]

# 异常停机原因（触发这些停机说明参数导致冲出赛道或超时，给予惩罚）
BAD_STOP_REASONS = {
    "no_line",
    "turn_timeout_or_gyro_lost",
    "turn_over_120deg",
    "turn_over_limit",
    "marker_or_junction_timeout",
    "step_timeout",
    "grid_entry_not_found",
    "grid_imu",
    "control_overrun",
    "no_clear_line_progress",
    "no_progress",
    "run_timeout",
    "symbol_line_not_found",
}


# ==========================================
# 一、纯 NumPy 贝叶斯优化器（高斯过程 + Expected Improvement）
# ==========================================
class BayesianTuner:
    """专为“真机抱车试跑”设计的少样本黑盒优化器，候选参数仍需逐次上车验证"""

    def __init__(self, tune_base=True, fixed_base=400, seed=2026):
        self.tune_base = tune_base
        self.fixed_base = int(fixed_base)
        self.rng = np.random.default_rng(seed)

        self.active_indices = [0, 1, 2, 3, 4] if tune_base else [0, 1, 2, 3]
        self.low = np.array([PARAM_SPECS[i][2] for i in self.active_indices], dtype=np.float64)
        self.high = np.array([PARAM_SPECS[i][3] for i in self.active_indices], dtype=np.float64)
        self.default_vec = np.array([PARAM_SPECS[i][4] for i in self.active_indices], dtype=np.float64)
        self.dim = len(self.active_indices)

        self.X_hist = []  # 原始整数参数列表
        self.y_hist = []  # 对应得分列表

    def _to_unit(self, x):
        return np.clip((np.asarray(x, dtype=np.float64) - self.low) / (self.high - self.low), 0.0, 1.0)

    def _from_unit(self, u):
        raw = self.low + np.asarray(u, dtype=np.float64) * (self.high - self.low)
        return np.rint(np.clip(raw, self.low, self.high)).astype(int)

    def _full_param_dict(self, active_vals):
        vals = [int(v) for v in active_vals]
        if not self.tune_base:
            vals.append(self.fixed_base)
        return {
            "kp": vals[0],
            "kd": vals[1],
            "knl": vals[2],
            "kgz": vals[3],
            "base": vals[4],
        }

    def add_observation(self, param_dict, score):
        vec = [int(param_dict[PARAM_SPECS[i][0]]) for i in self.active_indices]
        self.X_hist.append(vec)
        self.y_hist.append(float(score))

    def get_best(self):
        if not self.y_hist:
            return None, None
        best_i = int(np.argmax(self.y_hist))
        return self._full_param_dict(self.X_hist[best_i]), self.y_hist[best_i]

    def _rbf_kernel(self, A, B, length_scale=0.35):
        # 计算两个归一化点集之间的 RBF 协方差矩阵
        diff = A[:, None, :] - B[None, :, :]
        dist2 = np.sum(diff ** 2, axis=2)
        return np.exp(-0.5 * dist2 / (length_scale ** 2))

    @staticmethod
    def _norm_pdf(z):
        return np.exp(-0.5 * z ** 2) / np.sqrt(2.0 * np.pi)

    @staticmethod
    def _norm_cdf(z):
        # 用高精度误差函数近似标准正态累积分布，免去 scipy 依赖
        # 向量化实现（erf 近似误差 < 1.5e-7）
        x = np.asarray(z, dtype=np.float64) / np.sqrt(2.0)
        sign = np.sign(x)
        ax = np.abs(x)
        t = 1.0 / (1.0 + 0.3275911 * ax)
        y = 1.0 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t * np.exp(-ax * ax)
        return 0.5 * (1.0 + sign * y)

    def suggest_next(self):
        """推荐下一组待测试的整数参数字典"""
        n = len(self.X_hist)
        # 第 1 趟：先测经典保守基准，建立参照线
        if n == 0:
            return self._full_param_dict(self.default_vec.astype(int))

        # 第 2~5 趟：在安全核心区内做均匀探索（避免一上来冲进极端角落）
        if n < 5:
            for _ in range(50):
                u = self.rng.uniform(0.15, 0.85, size=self.dim)
                cand = self._from_unit(u)
                if cand.tolist() not in self.X_hist:
                    return self._full_param_dict(cand)

        # 第 6 趟起：拟合高斯过程并最大化 Expected Improvement (EI)
        X_u = self._to_unit(self.X_hist)
        y_arr = np.asarray(self.y_hist, dtype=np.float64)
        y_mean = float(np.mean(y_arr))
        y_std = float(np.std(y_arr))
        if y_std < 1e-6:
            y_std = 1.0
        y_norm = (y_arr - y_mean) / y_std

        noise_var = 0.03
        K = self._rbf_kernel(X_u, X_u) + noise_var * np.eye(n)
        L = np.linalg.cholesky(K)
        alpha = np.linalg.solve(L.T, np.linalg.solve(L, y_norm))

        # 生成 3000 个候选点（80% 全局 + 20% 当前最优点邻域精搜）
        n_global = 2400
        n_local = 600
        cands_global = self.rng.uniform(0.0, 1.0, size=(n_global, self.dim))
        best_u = X_u[int(np.argmax(y_arr))]
        cands_local = np.clip(best_u + self.rng.normal(0.0, 0.14, size=(n_local, self.dim)), 0.0, 1.0)
        cands_u = np.vstack([cands_global, cands_local])

        K_star = self._rbf_kernel(cands_u, X_u)
        mu = K_star @ alpha
        v = np.linalg.solve(L, K_star.T)
        var = np.maximum(1.0 - np.sum(v ** 2, axis=0), 1e-9)
        sigma = np.sqrt(var)

        best_y = float(np.max(y_norm))
        xi = 0.05
        imp = mu - best_y - xi
        z = imp / sigma
        ei = imp * self._norm_cdf(z) + sigma * self._norm_pdf(z)

        order = np.argsort(-ei)
        for idx in order:
            cand_int = self._from_unit(cands_u[idx])
            if cand_int.tolist() not in self.X_hist:
                return self._full_param_dict(cand_int)

        # 兜底随机扰动
        return self._full_param_dict(self._from_unit(self.rng.uniform(0.0, 1.0, size=self.dim)))


# ==========================================
# 二、黑匣子日志解析与自动打分器
# ==========================================
def parse_trace_lines(lines):
    """解析固件 dump_trace() 输出的 #T,... 行"""
    samples = []
    for raw_line in lines:
        line = raw_line.strip()
        if not line.startswith("#T,"):
            continue
        parts = line.split(",")
        if len(parts) < 12:
            continue
        try:
            samples.append({
                "t": int(parts[1]),
                "state": int(parts[2]),
                "mask": int(parts[3]),
                "pos": int(parts[4]),
                "left": int(parts[5]),
                "right": int(parts[6]),
                "yaw10": int(parts[7]),
                "gyro_ok": int(parts[8]),
                "dt": int(parts[9]),
                "raw_bits": parts[10],
                "node": int(parts[11]),
            })
        except ValueError:
            continue
    return samples


def should_skip_observation(is_free_follow, stop_reason, duration_s, dist_m=None):
    """过滤手动起步即停的无效短跑，避免污染贝叶斯历史"""
    if stop_reason != "user":
        return False, ""
    if not is_free_follow:
        if duration_s < 1.0 or (dist_m is not None and dist_m < 0.25):
            return True, "决赛模式起步未满 1.0s 或 0.25m 即手动急停，视为人为取消本趟"
    else:
        if duration_s < 0.8 and (dist_m is None or dist_m < 0.15):
            return True, "纯循线模式起步未满 0.8s 即手动急停，视为人为取消本趟"
    return False, ""


def score_trace(samples, stop_reason="user", expected_duration_s=5.0, is_free_follow=True):
    """
    根据 20ms 黑匣子数据自动给这一趟试跑打分：
      得分 = 有效行驶时长与速度分 - 循迹误差 RMSE 扣分 - 车身摆动抖动扣分 - 异常停机重罚
    """
    # 过滤出真正在跑的帧（state != 0(WAIT) 且 state != 8(STOP)）
    run_samples = [s for s in samples if s["state"] not in (0, 8)]
    if len(run_samples) < 5:
        return -150.0, {
            "samples": len(run_samples),
            "duration_s": 0.0,
            "pos_rmse": 99.9,
            "yaw_jitter": 99.9,
            "avg_pwm": 0.0,
            "detail": "有效行驶样本不足 5 帧",
        }

    t_arr = np.array([s["t"] for s in run_samples], dtype=np.float64)
    pos_arr = np.array([s["pos"] for s in run_samples], dtype=np.float64)
    yaw_arr = np.array([s["yaw10"] for s in run_samples], dtype=np.float64)

    # 统计实际驱动 PWM（排除 30000 电子刹车特殊值）
    pwms = []
    for s in run_samples:
        if abs(s["left"]) < 2000 and abs(s["right"]) < 2000:
            pwms.append(0.5 * (s["left"] + s["right"]))
    avg_pwm = float(np.mean(pwms)) if pwms else 380.0

    duration_s = max(0.02, float((t_arr[-1] - t_arr[0]) / 1000.0))
    # 只在普通巡线状态(FC_LINE=1)评估贴线误差，避免过电阻/转弯切换瞬间拉偏统计
    line_samples = [s for s in run_samples if s["state"] == 1]
    if len(line_samples) >= 3:
        line_pos = np.array([s["pos"] for s in line_samples], dtype=np.float64)
        pos_rmse = float(np.sqrt(np.mean(line_pos ** 2)))
    else:
        pos_rmse = float(np.sqrt(np.mean(pos_arr ** 2)))

    # 用二阶差分衡量航向高频震荡/画龙程度
    if len(yaw_arr) >= 4:
        d2_yaw = np.diff(yaw_arr, n=2)
        yaw_jitter = float(np.sqrt(np.mean(d2_yaw ** 2)))
    else:
        yaw_jitter = 0.0

    # 分项得分设计（按有效时长比例折算速度奖，决赛模式下未完赛统一重罚）
    progress_score = min(duration_s / max(expected_duration_s, 1.0), 1.2) * 50.0
    speed_scale = 1.0 if stop_reason == "finish_line" else min(1.0, duration_s / max(expected_duration_s, 1.0))
    speed_bonus = max(0.0, (avg_pwm - 340.0) / 140.0) * 35.0 * speed_scale
    track_penalty = pos_rmse * 1.15
    jitter_penalty = yaw_jitter * 1.40
    is_bad = (stop_reason in BAD_STOP_REASONS) or ((not is_free_follow) and stop_reason != "finish_line")
    fail_penalty = 110.0 if is_bad else 0.0

    total = progress_score + speed_bonus - track_penalty - jitter_penalty - fail_penalty
    if fail_penalty > 0:
        fail_tag = "异常停机重罚" if (stop_reason in BAD_STOP_REASONS) else "未完赛中断重罚"
        fail_detail = f" | {fail_tag} -{fail_penalty:.1f} ({stop_reason})"
    else:
        fail_detail = ""
    info = {
        "samples": len(run_samples),
        "duration_s": round(duration_s, 2),
        "pos_rmse": round(pos_rmse, 2),
        "yaw_jitter": round(yaw_jitter, 2),
        "avg_pwm": round(avg_pwm, 1),
        "source": "trace",
        "detail": (
            f"时长/完成分 +{progress_score:.1f} | 速度加分 +{speed_bonus:.1f} | "
            f"偏线扣分 -{track_penalty:.1f} | 抖动扣分 -{jitter_penalty:.1f}"
            + fail_detail
        ),
    }
    return round(float(total), 2), info


def parse_summary_line(line):
    """解析固件 !R 输出的 #SUM,... 全程实时统计摘要"""
    text = line.strip()
    if not text.startswith("#SUM,"):
        return None
    parts = text.split(",")
    if len(parts) < 14:
        return None
    try:
        return {
            "dur_ms": int(parts[1]),
            "run_n": int(parts[2]),
            "line_n": int(parts[3]),
            "line_pos2_sum": int(parts[4]),
            "all_pos2_sum": int(parts[5]),
            "yaw_n": int(parts[6]),
            "yaw_d2_sum": int(parts[7]),
            "pwm_n": int(parts[8]),
            "pwm_sum": int(parts[9]),
            "dist_mm": int(parts[10]),
            "step_idx": int(parts[11]),
            "total_steps": int(parts[12]),
            "why_name": parts[13].strip(),
            "raw": text,
        }
    except ValueError:
        return None


def score_summary(summary, stop_reason_override=None, expected_duration_s=6.0, is_free_follow=None):
    """根据 STM32 全程无损实时统计摘要打分（不受 12s 黑匣子容量限制）"""
    if is_free_follow is None:
        is_free_follow = (summary.get("total_steps", 0) == 0)

    run_n = summary["run_n"]
    if run_n < 5:
        return -150.0, {
            "samples": run_n,
            "duration_s": 0.0,
            "pos_rmse": 99.9,
            "yaw_jitter": 99.9,
            "avg_pwm": 0.0,
            "dist_m": round(summary["dist_mm"] / 1000.0, 2),
            "step_progress": "FREE_FOLLOW" if is_free_follow else f"{summary['step_idx']}/{summary['total_steps']}",
            "source": "summary",
            "detail": "有效行驶样本不足 5 帧",
        }

    duration_s = max(0.02, float(summary["dur_ms"]) / 1000.0)
    if summary["line_n"] >= 3:
        pos_rmse = float(np.sqrt(summary["line_pos2_sum"] / summary["line_n"]))
    else:
        pos_rmse = float(np.sqrt(summary["all_pos2_sum"] / run_n))

    if summary["yaw_n"] >= 1:
        yaw_jitter = float(np.sqrt(summary["yaw_d2_sum"] / summary["yaw_n"]))
    else:
        yaw_jitter = 0.0

    if summary["pwm_n"] >= 1:
        avg_pwm = float(summary["pwm_sum"] / summary["pwm_n"])
    else:
        avg_pwm = 380.0

    reason = summary["why_name"]
    if not reason or reason == "none":
        reason = stop_reason_override or "user"

    time_bonus = 0.0
    if not is_free_follow:
        total_steps = max(int(summary.get("total_steps", 1)), 1)
        if reason == "finish_line":
            progress_score = 60.0
            finish_bonus = 25.0
            if duration_s < expected_duration_s:
                time_bonus = min(15.0, (expected_duration_s - duration_s) / max(expected_duration_s, 1.0) * 30.0)
            speed_scale = 1.0
            fail_penalty = 0.0
        else:
            step_ratio = min(1.0, float(summary["step_idx"]) / total_steps)
            progress_score = step_ratio * 60.0
            finish_bonus = 0.0
            speed_scale = step_ratio
            # 决赛模式下未冲过终点线的一切停机（含半路手动急停救车）均记未完赛重罚
            fail_penalty = 110.0
        progress_label = f"关卡进度分 +{progress_score:.1f} ({summary['step_idx']}/{total_steps})"
        step_progress = f"{summary['step_idx']}/{total_steps}"
    else:
        if reason == "finish_line":
            progress_score = 60.0
            finish_bonus = 20.0
            speed_scale = 1.0
        else:
            progress_score = min(duration_s / max(expected_duration_s, 1.0), 1.2) * 50.0
            finish_bonus = 0.0
            speed_scale = min(1.0, duration_s / max(expected_duration_s, 1.0))
        fail_penalty = 110.0 if (reason in BAD_STOP_REASONS) else 0.0
        progress_label = f"时长/完成分 +{progress_score:.1f}"
        step_progress = "FREE_FOLLOW"

    speed_bonus = max(0.0, (avg_pwm - 340.0) / 140.0) * 35.0 * speed_scale
    track_penalty = pos_rmse * 1.15
    jitter_penalty = yaw_jitter * 1.40

    total = progress_score + finish_bonus + time_bonus + speed_bonus - track_penalty - jitter_penalty - fail_penalty
    dist_m = round(summary["dist_mm"] / 1000.0, 2)
    detail_parts = [progress_label]
    if finish_bonus > 0:
        detail_parts.append(f"冲线完赛加分 +{finish_bonus:.1f}")
    if time_bonus > 0:
        detail_parts.append(f"省时提速奖 +{time_bonus:.1f}")
    detail_parts.extend([
        f"速度加分 +{speed_bonus:.1f}",
        f"偏线扣分 -{track_penalty:.1f}",
        f"抖动扣分 -{jitter_penalty:.1f}",
        f"里程={dist_m:.2f}m",
    ])
    if fail_penalty > 0:
        fail_tag = "异常停机重罚" if (reason in BAD_STOP_REASONS) else "未完赛中断重罚"
        detail_parts.append(f"{fail_tag} -{fail_penalty:.1f} ({reason})")

    info = {
        "samples": run_n,
        "duration_s": round(duration_s, 2),
        "pos_rmse": round(pos_rmse, 2),
        "yaw_jitter": round(yaw_jitter, 2),
        "avg_pwm": round(avg_pwm, 1),
        "dist_m": dist_m,
        "step_progress": step_progress,
        "source": "summary",
        "detail": " | ".join(detail_parts),
    }
    return round(float(total), 2), info


# ==========================================
# 三、蓝牙串口交互客户端（替代手机蓝牙终端）
# ==========================================
class BluetoothCarClient:
    def __init__(self, port, baud=9600):
        import serial
        self.ser = serial.Serial(port, baudrate=baud, timeout=0.05)
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def close(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def send_cmd(self, text):
        self.ser.write(text.encode("ascii"))
        self.ser.flush()

    def read_lines_until(self, prefix_list, timeout_s=2.5):
        """等待直到串口收到指定前缀的某一行，返回 (命中行, 期间收到的所有行)"""
        deadline = time.time() + timeout_s
        collected = []
        buf = ""
        while time.time() < deadline:
            raw = self.ser.read(256)
            if raw:
                buf += raw.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip("\r ")
                    if line:
                        collected.append(line)
                        for p in prefix_list:
                            if p in line:
                                return line, collected
            else:
                time.sleep(0.01)
        return None, collected

    def read_trace_until_end(self, idle_timeout_s=1.8, max_total_s=45.0):
        """基于空闲超时的黑匣子接收：只要持续有字节到达就不超时，确保完整收到 #TRACE END"""
        start_t = time.time()
        last_rx_t = start_t
        collected = []
        buf = ""
        trace_count = 0
        while True:
            now = time.time()
            if now - last_rx_t >= idle_timeout_s or now - start_t >= max_total_s:
                return False, collected
            raw = self.ser.read(512)
            if raw:
                last_rx_t = time.time()
                buf += raw.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip("\r ")
                    if not line:
                        continue
                    collected.append(line)
                    if line.startswith("#T,"):
                        trace_count += 1
                        if trace_count % 100 == 0:
                            print(f"    ...已回收 {trace_count} 帧黑匣子数据", flush=True)
                    if "#TRACE END" in line:
                        return True, collected
            else:
                time.sleep(0.01)

    @staticmethod
    def _parse_cfg_line(line):
        """解析固件输出的 CFG TRACK=... GRID=... JUMP=... MODE=... 行"""
        cfg = {"raw": line}
        for token in line.split()[1:]:
            if "=" in token:
                k, v = token.split("=", 1)
                cfg[k.strip().upper()] = v.strip()
        return cfg

    def query_cfg(self, timeout_s=2.0):
        """发送 !Q 并等待 CFG 状态行（可一次收齐 ML_PARAM 与 CFG）"""
        self.ser.reset_input_buffer()
        self.send_cmd("!Q\n")
        hit, lines = self.read_lines_until(["CFG "], timeout_s=timeout_s)
        if hit:
            return self._parse_cfg_line(hit), lines
        return None, lines

    def grid_config(self, command):
        self.ser.reset_input_buffer()
        self.send_cmd(command)
        hit, _ = self.read_lines_until(["CFG ", "GRID refused:", "FAST refused:"], timeout_s=2.0)
        if hit and hit.startswith("CFG "):
            return self._parse_cfg_line(hit)
        return None

    def select_grid(self, digits):
        if not re.fullmatch(r"[1-9]{3}", digits) or len(set(digits)) != 3:
            return None
        cfg = self.grid_config(f"!N{''.join(sorted(digits))}\n")
        if cfg and grid_number(cfg) == "".join(sorted(digits)):
            return cfg
        return None

    def sync_scene_config(self, scene_tag):
        """根据场景标签自动同步小车运行模式与左右镜像"""
        tag = scene_tag.strip().lower()
        if tag == "dorm" or "dorm" in tag or "free" in tag:
            target_mode = "FREE_FOLLOW"
            target_track = "A_NORMAL"
        elif tag == "final_b" or (tag.startswith("final") and tag.endswith("_b")):
            target_mode = "FINAL_RACE"
            target_track = "B_MIRROR"
        elif tag in ("final", "final_a"):
            target_mode = "FINAL_RACE"
            target_track = "A_NORMAL"
        else:
            target_mode = None
            target_track = None

        cfg, _ = self.query_cfg()
        if cfg is None:
            print("[提示] 未收到小车 CFG 状态（可能为旧固件或未停稳），请发车前手动输入 !q 核对模式。")
            return

        if cfg.get("SPD") == "1218" and cfg.get("FAST") != "OFF":
            # 例如上次试跑后串口中断，防止把提速档的数据混进 ML 历史。
            cfg = self.grid_config("!F0\n")
            if not cfg or cfg.get("FAST") != "OFF":
                print("未能确认已返回原速，调参已取消。")
                return False
        if target_mode and cfg.get("MODE") != target_mode:
            self.ser.reset_input_buffer()
            self.send_cmd("b")
            hit, _ = self.read_lines_until(["CFG "], timeout_s=1.5)
            if hit:
                cfg = self._parse_cfg_line(hit)
                print(f"[自动同步] 已按场景 [{scene_tag}] 自动发送 b -> MODE={cfg.get('MODE')}")
            else:
                print(f"[警告] 自动发送 b 切换 MODE={target_mode} 后未收到 CFG 确认，请发车前输入 !q 核对。")

        if target_track and cfg.get("TRACK") != target_track:
            self.ser.reset_input_buffer()
            self.send_cmd("m")
            hit, _ = self.read_lines_until(["CFG "], timeout_s=1.5)
            if hit:
                cfg = self._parse_cfg_line(hit)
                print(f"[自动同步] 已按场景 [{scene_tag}] 自动发送 m -> TRACK={cfg.get('TRACK')}")
            else:
                print(f"[警告] 自动发送 m 切换 TRACK={target_track} 后未收到 CFG 确认，请发车前输入 !q 核对。")

        print(f"[小车模式已确认] {cfg['raw']}")

    def fetch_run_summary(self, timeout_s=1.2):
        """发送 !R 读取 STM32 全程无损实时统计摘要，未收到返回 None（向下兼容旧固件）"""
        self.ser.reset_input_buffer()
        self.send_cmd("!R\n")
        hit, _ = self.read_lines_until(["#SUM,"], timeout_s=timeout_s)
        if hit:
            return parse_summary_line(hit)
        return None

    def dump_raw_trace(self, idle_timeout_s=1.8, max_total_s=45.0):
        """发送 t 读取最近 12 秒（600 帧）20ms 高清黑匣子原始行"""
        self.ser.reset_input_buffer()
        self.send_cmd("t")
        return self.read_trace_until_end(idle_timeout_s=idle_timeout_s, max_total_s=max_total_s)

    def set_params(self, p):
        self.ser.reset_input_buffer()
        cmd = f"!P {p['kp']} {p['kd']} {p['knl']} {p['kgz']} {p['base']}\n"
        self.send_cmd(cmd)
        hit, lines = self.read_lines_until(["ML_SET", "ML_ERR"], timeout_s=2.0)
        if hit and "ML_SET" in hit:
            return True, hit
        return False, hit or f"未收到 ML_SET（收到 {len(lines)} 行）"

    def run_and_collect_trace(self, grid_cmd=None):
        """单测只发专用指令。旧固件、超时或错误应答均不回退为全图 g。"""
        import msvcrt

        live_lines = []
        raw_capture = {
            "go_ack": "",
            "live_lines": live_lines,
            "summary_raw": None,
            "trace_lines": [],
        }

        self.ser.reset_input_buffer()
        self.send_cmd(grid_cmd if grid_cmd is not None else "g")
        hit, pre_lines = self.read_lines_until(["GO PWM=", "GO refused:"], timeout_s=2.0)
        if hit is None:
            self.send_cmd("s")
            raw_capture["live_lines"].extend(pre_lines)
            return False, "未收到发车应答（请确认电源与蓝牙连接正常）", [], "no_ack", raw_capture
        if "GO refused:" in hit:
            raw_capture["live_lines"].extend(pre_lines)
            return False, hit, [], "refused", raw_capture

        if grid_cmd is not None and "NEXT=GRID_APPROACH" not in hit:
            self.send_cmd("s")
            return False, "未确认九宫格入口，已发急停", [], "wrong_mode", raw_capture

        raw_capture["go_ack"] = hit
        print(f"  [已发车] {hit}")
        print("  运行中按回车、空格或 s 急停。")

        stop_reason = "user"
        stopped_by_car = False
        buf = ""
        start_t = time.time()
        while not stopped_by_car:
            # 检测用户是否按下回车/空格提前停车
            if msvcrt.kbhit():
                key = msvcrt.getwch()
                if key in ("\r", "\n", " ", "s", "S"):
                    print("  [收到键盘指令] 立即发送 s 刹车并收集本趟数据...")
                    self.send_cmd("s")
                    stop_reason = "user"
                    time.sleep(0.25)
                    break

            raw = self.ser.read(256)
            if raw:
                buf += raw.decode("utf-8", errors="ignore")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip("\r ")
                    if not line:
                        continue
                    live_lines.append(line)
                    if line.startswith(">> "):
                        print(f"    状态变化：{line}")
                        if line.startswith(">> STOP"):
                            parts = line.split()
                            stop_reason = parts[2] if len(parts) >= 3 else "stop"
                            stopped_by_car = True
                            time.sleep(0.2)
                            break
                    elif grid_cmd is not None and line.startswith("T:") and " STOP " in line and " WHY:" in line:
                        stop_reason = line.split(" WHY:", 1)[1].split()[0]
                        stopped_by_car = True
                        break

            if stopped_by_car:
                break
            if time.time() - start_t > 120.0:
                print("  [超时保护] 运行超过 120s，自动发送 s 停车")
                self.send_cmd("s")
                stop_reason = "timeout"
                time.sleep(0.25)
                break
            time.sleep(0.01)

        # 优先尝试读取 !R 全程无损实时统计摘要（0.1s 回收且不受 12s 容量限制）
        time.sleep(0.15)
        summary = self.fetch_run_summary(timeout_s=1.2)
        if summary is not None:
            raw_capture["summary_raw"] = summary.get("raw")
            eff_reason = (
                summary["why_name"]
                if (summary.get("why_name") and summary["why_name"] != "none")
                else stop_reason
            )
            print(
                f"  [全程摘要] 0.1s 回收完毕（全时长无损统计，采样={summary['run_n']}帧 / "
                f"{summary['dur_ms']/1000.0:.2f}s / {summary['dist_mm']/1000.0:.2f}m）"
            )
            if eff_reason in BAD_STOP_REASONS:
                print(f"  [异常排障] 检测到异常停机 ({eff_reason})，自动抓取最后 12s 高清 20ms 黑匣子存盘...")
                got_end, dump_lines = self.dump_raw_trace(idle_timeout_s=1.8, max_total_s=45.0)
                if not got_end:
                    print("  [提示] 黑匣子等待超时，已尽可能保存已收到样本")
                raw_capture["trace_lines"] = dump_lines
            return True, "SUMMARY", summary, eff_reason, raw_capture

        # 未收到 #SUM 时自动回退为旧固件 t 导出最近 12s 黑匣子
        print("  [兼容回退] 未收到 !R 全程摘要（若未烧录最新固件属正常），自动改用 t 读取最近 12s 黑匣子...")
        got_end, dump_lines = self.dump_raw_trace(idle_timeout_s=1.8, max_total_s=45.0)
        if not got_end:
            print("  [提示] 黑匣子等待超时，已尽可能解析已收到样本")
        raw_capture["trace_lines"] = dump_lines
        samples = parse_trace_lines(dump_lines)
        return True, "TRACE", samples, stop_reason, raw_capture


# ==========================================
# 四、结果存档与可视化进度图
# ==========================================
def save_trial_log(scene_tag, trial_num, params, score, stop_reason, info, raw_capture):
    """把本趟手机同款 200ms 实时遥测、状态跳变、!R 摘要和可选 20ms 黑匣子写入 logs/ 目录"""
    os.makedirs(LOG_DIR, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    log_path = os.path.join(LOG_DIR, f"{scene_tag}_trial{trial_num:02d}_{ts}.log")
    with open(log_path, "w", encoding="utf-8") as f:
        f.write(f"# Scene: {scene_tag} | Trial: {trial_num} | Time: {ts}\n")
        f.write(f"# Params: {json.dumps(params, ensure_ascii=False)}\n")
        f.write(f"# Score: {score} | StopReason: {stop_reason}\n")
        f.write(f"# Info: {info.get('detail', '')}\n")
        if raw_capture.get("go_ack"):
            f.write(f"# GO: {raw_capture['go_ack']}\n")
        f.write("\n# === Live Telemetry & State Events ===\n")
        for ln in raw_capture.get("live_lines", []):
            f.write(ln + "\n")
        if raw_capture.get("summary_raw"):
            f.write("\n# === Full-Run Summary (!R) ===\n")
            f.write(raw_capture["summary_raw"] + "\n")
        if raw_capture.get("trace_lines"):
            f.write("\n# === 20ms High-Res Trace (t) ===\n")
            for ln in raw_capture["trace_lines"]:
                f.write(ln + "\n")
    return log_path


def append_trace_to_log(log_path, scene_tag, dump_lines):
    """把手动输入 t 抓到的 20ms 高清黑匣子追加写入最近一趟日志（若无则新建）"""
    os.makedirs(LOG_DIR, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    if not log_path or not os.path.exists(log_path):
        log_path = os.path.join(LOG_DIR, f"{scene_tag}_manual_trace_{ts}.log")
    with open(log_path, "a", encoding="utf-8") as f:
        f.write(f"\n# === Manual 20ms High-Res Trace (t) at {ts} ===\n")
        for ln in dump_lines:
            f.write(ln + "\n")
    return log_path


def save_history_and_plot(history, history_path, plot_path):
    with open(history_path, "w", encoding="utf-8") as f:
        json.dump(history, f, ensure_ascii=False, indent=2)

    if not history:
        return

    trials = np.arange(1, len(history) + 1)
    scores = [h["score"] for h in history]
    best_so_far = np.maximum.accumulate(scores)

    fig, axes = plt.subplots(1, 2, figsize=(12.0, 4.5), dpi=135)
    axes[0].plot(trials, scores, "o--", color="#1f77b4", alpha=0.8, label="每趟实跑得分")
    axes[0].plot(trials, best_so_far, "-", color="#d62728", linewidth=2.4, label="历史最优纪录")
    axes[0].set_title("蓝牙在线贝叶斯自动调参进化曲线")
    axes[0].set_xlabel("试跑趟数 (Trial)")
    axes[0].set_ylabel("综合控制得分")
    axes[0].legend(loc="lower right")
    axes[0].grid(True, linestyle="--", alpha=0.35)

    best_idx = int(np.argmax(scores))
    best_p = history[best_idx]["params"]
    base_p = history[0]["params"]
    keys = ["kp", "kd", "knl", "kgz", "base"]
    x_pos = np.arange(len(keys))
    w = 0.35
    axes[1].bar(x_pos - w / 2, [base_p[k] for k in keys], width=w, color="#ff7f0e", label="第 1 趟初始参数")
    axes[1].bar(x_pos + w / 2, [best_p[k] for k in keys], width=w, color="#2ca02c", label=f"第 {best_idx + 1} 趟最优参数")
    axes[1].set_xticks(x_pos)
    axes[1].set_xticklabels(["Kp", "Kd", "Knl(非线性)", "Kgz(陀螺阻尼)", "Base PWM"])
    axes[1].set_title(f"最优参数对比（最高分 {scores[best_idx]:.1f} vs 初始 {scores[0]:.1f}）")
    axes[1].set_ylabel("参数数值")
    axes[1].legend(loc="upper left")
    axes[1].grid(True, axis="y", linestyle="--", alpha=0.35)

    plt.tight_layout()
    plt.savefig(plot_path)
    plt.close(fig)


# ==========================================
# 五、离线仿真演示模式（--demo，免连车自检全链路）
# ==========================================
def simulate_trace_from_params(p, rng):
    """生成真实格式的 #T,... 黑匣子文本行，用于自检 parse_trace_lines / score_trace / BayesianTuner"""
    kp, kd, knl, kgz, base = p["kp"], p["kd"], p["knl"], p["kgz"], p["base"]
    # 模拟物理规律：过弯需要适中 Kp/Kd + 一定的 Knl(急弯加力) + 一定的 Kgz(陀螺仪防甩尾)
    pos = 0.0
    vel_pos = 0.0
    yaw = 0.0
    gz = 0.0
    lines = ["#TRACE t_ms,state,mask_dec,pos,left_pwm,right_pwm,yaw10,gyro_ok,dt_ms,raw_X1_to_X8,next_id"]
    stop_reason = "user"
    speed_factor = base / 400.0

    for step in range(220):  # 220 * 20ms = 4.4s 含直道+S急弯
        t_ms = 1000 + step * 20
        # 赛道曲率：1.0s~2.0s 左急弯，2.4s~3.4s 右急弯
        curv = 0.0
        if 50 <= step <= 100:
            curv = 38.0 * np.sin((step - 50) / 50.0 * np.pi) * speed_factor
        elif 120 <= step <= 170:
            curv = -42.0 * np.sin((step - 120) / 50.0 * np.pi) * speed_factor

        corr = (pos * kp + vel_pos * kd * 0.25) / 70.0 + (pos * abs(pos) * knl) / 4900.0 - (gz * kgz) / 200.0
        corr = float(np.clip(corr, -155.0, 155.0))

        # 一阶滞后 + 赛道弯道离心推力
        gz_next = gz + 0.28 * (corr * 1.45 - gz)
        vel_pos = vel_pos + 0.22 * (curv - gz_next * 0.72 + rng.normal(0.0, 1.2) - vel_pos)
        pos += vel_pos * 0.16
        yaw += gz_next * 0.20
        gz = gz_next

        if abs(pos) > 78.0:
            stop_reason = "no_line"
            break

        left_pwm = int(np.clip(base + corr, 220, 500))
        right_pwm = int(np.clip(base - corr, 220, 500))
        lines.append(
            f"#T,{t_ms},1,24,{int(round(pos))},{left_pwm},{right_pwm},{int(round(yaw))},1,20,00011000,1"
        )

    lines.append("#TRACE END")
    return lines, stop_reason


def run_demo_mode():
    print("=== 离线演示自检模式（模拟 15 趟蓝牙贝叶斯自动调参全闭环） ===")
    tuner = BayesianTuner(tune_base=True, seed=2026)
    rng = np.random.default_rng(7)
    history = []
    history_path = os.path.join(OUT_DIR, "tuner_demo_history.json")
    plot_path = os.path.join(OUT_DIR, "tuner_progress.png")

    for trial in range(1, 16):
        cand = tuner.suggest_next()
        trace_lines, stop_reason = simulate_trace_from_params(cand, rng)
        samples = parse_trace_lines(trace_lines)
        score, info = score_trace(samples, stop_reason=stop_reason, expected_duration_s=4.4)
        tuner.add_observation(cand, score)
        history.append({"trial": trial, "params": cand, "score": score, "stop_reason": stop_reason, "info": info})
        print(
            f"  第 {trial:2d}/15 趟 | 参数 Kp={cand['kp']:3d} Kd={cand['kd']:3d} "
            f"Knl={cand['knl']:3d} Kgz={cand['kgz']:2d} Base={cand['base']:3d} "
            f"=> 得分 {score:6.2f} (RMSE={info['pos_rmse']:.1f}, 抖动={info['yaw_jitter']:.1f}, {stop_reason})"
        )

    best_p, best_s = tuner.get_best()
    save_history_and_plot(history, history_path, plot_path)
    print("\n==========================================")
    print(f"离线自检完成！第 1 趟基准分：{history[0]['score']:.2f} -> 最优得分：{best_s:.2f}")
    print(f"推荐最优参数：{best_p}")
    print(f"对应可直接发给单片机的指令：!P {best_p['kp']} {best_p['kd']} {best_p['knl']} {best_p['kgz']} {best_p['base']}")
    print(f"进度图已保存至：{plot_path}")
    print("==========================================")


# ==========================================
# 六、真机蓝牙在线自动调参主循环
# ==========================================
def grid_number(cfg):
    match = re.fullmatch(r"PLAN[1-4]\(([1-9]{3})\)", (cfg or {}).get("GRID", ""))
    return match.group(1) if match else None


def grid_ready(cfg, track):
    return bool(cfg and cfg.get("GT") == "1" and cfg.get("MODE") == "FINAL_RACE"
                and cfg.get("TRACK") == track and cfg.get("TURN") == "STOP_PIVOT"
                and grid_number(cfg))


def grid_session(car, mirror):
    """仅黑框调试。复用板上当前参数，不参加 ML 评分，不保存到 Flash。"""
    track = "B_MIRROR" if mirror else "A_NORMAL"
    tag = "grid_B" if mirror else "grid"
    cfg, _ = car.query_cfg()
    if not cfg or cfg.get("GT") != "1":
        print("[未发车] 没有收到 GT=1。请检查蓝牙并烧录支持九宫格单测的新固件。")
        return
    for field, target, key in (("MODE", "FINAL_RACE", "b"), ("TRACK", track, "m"),
                               ("TURN", "STOP_PIVOT", "k")):
        if cfg.get(field) != target:
            cfg = car.grid_config(key)
            if not cfg or cfg.get(field) != target:
                print(f"[未发车] 无法确认 {field}，请检查连接后重试。")
                return
    if not grid_ready(cfg, track):
        print("[未发车] 无法核对九宫格配置。")
        return
    print(f"\n【九宫格单测 · {track}】只跑九宫格，出口自动停车。不改 ML 参数，不写 Flash。")
    if "GRID_MM" in cfg and "PASS_MM" in cfg:
        distance_label = "转前对齐"
        print(f"板上格距 {cfg['GRID_MM']} mm，直穿固定推 {cfg['PASS_MM']} mm。d 只调整格内转前对齐。")
    else:
        distance_label = "格内直推"
        print("当前固件未报告格距，可能仍是旧版。请核对烧录版本。")
    print("单测使用独立发车指令。!q 回显的 FINAL_RACE 是底层路线模式。")
    print("把车头朝向菱形入口，前排探头距入口顶点约 25～40 cm，白线压在中间，静置半秒。")
    print("默认题号 468 / 248 / 138 / 349。先输入三位题号，看到确认后再单独按回车。")
    push_mm = 100
    selected = None
    trial = 0
    last_log = None
    while True:
        label = selected or "待选题"
        act = input(f"\n[九宫格单测 {label} · {distance_label} {push_mm} mm] 题号选题 | 回车单测 | d110 调距离(90～140) "
                    "| !q 核对 | t 存轨迹 | s 急停 | q 退出：").strip().lower()
        if act == "q":
            return
        if act == "s":
            car.send_cmd("s")
            continue
        if act == "!q":
            current, _ = car.query_cfg()
            print(current["raw"] if current else "未收到配置。")
            print(f"单测{distance_label} {push_mm} mm，正式配置保持不变。")
            continue
        if act == "t":
            complete, lines = car.dump_raw_trace()
            if lines:
                last_log = append_trace_to_log(last_log, tag, lines)
                print("已保存" if complete else "仅收到部分轨迹", last_log)
            else:
                print("未收到轨迹。")
            continue
        if act.startswith("d"):
            if re.fullmatch(r"d[0-9]{2,3}", act) and 90 <= int(act[1:]) <= 140:
                push_mm = int(act[1:])
                print(f"单测{distance_label}已设为 {push_mm} mm。入口对齐仍为 80 mm。")
            else:
                print("请输入 d90 到 d140，例如 d115。距离未变。")
            continue
        if act:
            selected = None
            cfg = car.select_grid(act)
            if grid_ready(cfg, track):
                selected = cfg["GRID"]
                print(f"[已选题] {selected} · {track}。小车尚未启动。")
            else:
                print("未选中。请检查题号是否在板上、赛道和连接，重新输入三位题号。")
            continue
        if not selected:
            print("请先输入三位题号，例如 138。")
            continue
        cfg, replies = car.query_cfg()
        if not grid_ready(cfg, track) or cfg["GRID"] != selected:
            selected = None
            print("[未发车] 配置已变化或通信中断，请重新选题。")
            continue
        digits = grid_number(cfg)
        command = f"!X{digits}{int(mirror)}{push_mm:03d}\n"
        ok, msg, _, reason, capture = car.run_and_collect_trace(grid_cmd=command)
        if not ok:
            print(f"[未确认发车] {msg}。检查居中、静止、陀螺仪和蓝牙。")
            continue
        trial += 1
        detail = "已完成出口停车" if reason == "grid_done" else f"中途停止 {reason}"
        params = {"plan": selected, "track": track, "push_mm": push_mm,
                  "grid_mm": cfg.get("GRID_MM"), "pass_mm": cfg.get("PASS_MM"),
                  "firmware": next((x for x in replies if x.startswith("ML_PARAM")), "")}
        last_log = save_trial_log(f"{tag}_{digits}_{push_mm}mm", trial, params, None,
                                  reason, {"detail": detail}, capture)
        print(f"[{detail}] 日志 {last_log}")
        print("将车放回入口前的直线，再按回车可重复本题。")


# 这两趟到过 FINAL_SPRINT，未完赛。只在手选模式 4 使用，独立记录，不参加 ML。
HEX_REFERENCE = {
    "A_NORMAL": dict(kp=147, kd=126, knl=97, kgz=12, base=400),
    "B_MIRROR": dict(kp=210, kd=80, knl=27, kgz=56, base=386),
}


# 后期五份 finish_line 的参数。A 两趟相同，B 选题时分别复现，不覆盖模式 4。
FINISH_B = {
    "138": dict(kp=232, kd=42, knl=56, kgz=11, base=371),
    "248": dict(kp=240, kd=33, knl=66, kgz=6, base=360),
    "349": dict(kp=240, kd=22, knl=46, kgz=10, base=360),
}
SPEED_KEYS = {"off": ("OFF", "!F0\n"), "end": ("END", "!F1\n"), "fast": ("FULL", "!F2\n")}


def finish_params(mirror, ticket):
    if mirror:
        # B468 无当天完赛样本，沿用同道 138 的参数。
        return FINISH_B.get(ticket, FINISH_B["138"]).copy(), ticket in FINISH_B
    return HEX_REFERENCE["A_NORMAL"].copy(), ticket in ("138", "349")


def set_speed(car, key):
    name, command = SPEED_KEYS[key]
    cfg = car.grid_config(command)
    return bool(cfg and cfg.get("SPD") == "1218" and cfg.get("FAST") == name
                and (key == "off" or cfg.get("VEL") == "1"))


def hex_session(car, mirror, *, finish=False):
    track = "B_MIRROR" if mirror else "A_NORMAL"
    params = HEX_REFERENCE[track].copy()
    tag = "hex1217_B" if mirror else "hex1217_A"
    cfg, _ = car.query_cfg()
    if not cfg or cfg.get("HEX") != "1217":
        print("未发车。请用 !q 核对 HEX=1217。")
        return
    for field, target, command in (("MODE", "FINAL_RACE", "b"), ("TRACK", track, "m"),
                                   ("TURN", "STOP_PIVOT", "k"), ("JUMP", "ON(60cm)", "j")):
        if cfg.get(field) != target:
            cfg = car.grid_config(command)
            if not cfg or cfg.get(field) != target:
                print(f"未发车。未确认 {field}，请重连。")
                return
    speed_board = cfg.get("SPD") == "1218"
    speed = "OFF"
    if speed_board and cfg.get("FAST") != speed and not set_speed(car, "off"):
        print("未确认原速档，请停车重连。")
        return
    if finish:
        tag = "speed1218_B" if mirror else "speed1218_A"
        print(f"\n【完赛参数 {track}】从起点出发，按题号加载参数。")
        if speed_board:
            print(f"调试从 OFF 开始，RESET 已存档位为 {cfg.get('RST_FAST', '?')}。")
            print("off 原速 | end 只提末段 | fast 再加入格前直道。换档后重新试跑再保存。")
        else:
            print("当前为旧固件，只可复测原速。提速需先烧录 SPD=1218。")
    else:
        print(f"\n【全程复测 {track}】从起点出发，保持 早期参考参数 {params}")
    print("不训练，不自动写入。先选题，再单独回车。换道请退出后重新选 A 或 B。")
    selected = tested = None
    trial = 0
    while True:
        hint = f" · {speed} · off/end/fast" if finish and speed_board else ""
        act = input(f"\n[{track} · {selected or '待选题'}{hint}] 三位题号 | 回车跑全程 | !q 查看 | s 急停 | "
                    "a 保存本次试跑配置到 Flash | q 退出 > ").strip().lower()
        if act == "q":
            if finish and speed_board and speed != "OFF" and not set_speed(car, "off"):
                print("未确认调试档回到 OFF，下次发车前用 !q 核对。")
            return
        if act == "s":
            car.send_cmd("s")
            continue
        if finish and act in SPEED_KEYS:
            if not speed_board:
                print("旧固件仅支持原速，没有发送切档命令。")
                continue
            tested = None
            if not set_speed(car, act):
                speed = "?"
                print("未确认档位，暂停发车。检查速度环、SPRINT=560、连接后重选档位。")
                continue
            speed = SPEED_KEYS[act][0]
            print(f"调试 FAST={speed}，尚未发车。RESET 档位须另按 a 保存。")
            continue
        if act == "!q":
            _, lines = car.query_cfg()
            for line in lines:
                if line.startswith(("ML_PARAM", "CFG ")):
                    print(line)
            continue
        if re.fullmatch("[0-9]{3}", act):
            cfg = car.select_grid(act)
            selected = cfg["GRID"] if cfg and grid_number(cfg) == "".join(sorted(act)) else None
            tested = None
            print(f"已选 {selected}，尚未发车。" if selected else "选题未确认，请重选。")
            if finish and selected:
                params, measured = finish_params(mirror, grid_number(cfg))
                print(f"本题试跑参数 {params}")
                if not measured:
                    source = "B138" if mirror else "A138/349"
                    print(f"暂无本组合的完赛记录，沿用 {source} 参数，请先用 off 验证。")
            continue
        if act not in ("", "a") or not selected:
            print("未发车。请先输入有效题号。")
            continue
        cfg, replies = car.query_cfg()
        if (not grid_ready(cfg, track) or cfg.get("HEX") != "1217" or cfg.get("JUMP") != "ON(60cm)"
                or cfg["GRID"] != selected
                or (speed_board and (cfg.get("SPD") != "1218" or speed == "?"
                                     or cfg.get("FAST") != speed or (finish and cfg.get("VEL") != "1")))
                or (not speed_board and cfg.get("FAST", "OFF") != "OFF")):
            selected = tested = None
            print("配置变化或通信中断，已取消。请检查车道、题号与版本。")
            continue
        if act == "a":
            if tested is None:
                print("尚未试跑当前配置，未保存。")
                continue
            current = next((s for s in replies if s.startswith("ML_PARAM ")), "")
            if current.split()[1:] != tested:
                print("板上参数已变化或未收到参数，未保存。请重新试跑。")
                continue
            car.send_cmd("a")
            ack, _ = car.read_lines_until(["SAVED!", "SAVE_FAILED", "SAVE refused"], timeout_s=2.0)
            print(ack or "未确认写入，请检查板端回显。")
            continue
        ok, reply = car.set_params(params)
        actual = BluetoothCarClient._parse_cfg_line(reply) if ok else {}
        if not ok or any(actual.get(k.upper()) != str(v) for k, v in params.items()):
            print("未确认参数，已取消。", reply)
            continue
        tested = None
        if finish and (actual.get("SPRINT") != "560" or actual.get("PIV") != "310"):
            print("未发车。完赛档需 SPRINT=560、PIV=310，请用 !q 检查。")
            continue
        ok, msg, _, reason, capture = car.run_and_collect_trace()
        if not ok:
            print("未确认发车。", msg)
            continue
        trial += 1
        tested = reply.split()[1:]
        detail = f"{selected} {track} {reply}"
        if finish:
            detail += f" FAST={speed}"
            if speed_board and f"FAST={speed}" not in capture.get("go_ack", "").split():
                tested = None
                print("发车回显未确认档位，本趟不允许保存。")
            elif speed != "OFF" and reason != "finish_line":
                tested = None
                print("本次提速未确认完赛。请重试或输入 off 回原速试跑后保存。")
        path = save_trial_log(tag, trial, params, None, reason, {"detail": detail}, capture)
        print(f"[{reason}] {detail}\n日志 {path}")


def open_car(port_name):
    try:
        return BluetoothCarClient(port_name, baud=9600)
    except OSError as exc:
        raise SystemExit(
            f"无法打开或初始化串口 {port_name}。请确认 HC-05 已通电并配对，"
            "核对 COM 口，关闭占用串口的其他窗口后重试。"
            f"\n系统提示：{exc}"
        ) from None


def grid_console(port_name, mirror, *, full_replay=False, finish=False):
    car = open_car(port_name)
    try:
        if full_replay:
            hex_session(car, mirror, finish=finish)
        else:
            grid_session(car, mirror)
    except KeyboardInterrupt:
        car.send_cmd("s")
        print("已发送急停。")
    finally:
        car.close()


def run_live_mode():
    import serial.tools.list_ports

    print("==========================================")
    print("  STM32 寻迹小车 — 蓝牙机器学习自动调参器")
    print("==========================================")

    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("[未检测到串口] 请先在 Windows 蓝牙设置里配对 HC-05，或查看设备管理器 COM 口。")
        return

    print("\n检测到以下可用串口：")
    for idx, port_info in enumerate(ports, start=1):
        print(f"  [{idx}] {port_info.device} — {port_info.description}")

    sel = input("\n请输入序号或直接输入 COM 口名（例如 COM4）：").strip()
    if sel.isdigit() and 1 <= int(sel) <= len(ports):
        port_name = ports[int(sel) - 1].device
    elif sel.upper().startswith("COM"):
        port_name = sel.upper()
    else:
        print("输入无效，已退出。")
        return

    mode_in = input("\n请选择模式：\n  [1] 固定车速，调 4 个转向参数\n  [2] 5 参数全自动调优（含基础车速 PWM）\n  [3] 九宫格单测（入口前起跑，出口自动停）\n  [4] 早期固定参数全程复测（从起点出发，不训练）\n  [5] 完赛参数，原速 / 末段 / 两段提速（不训练）\n请输入 1 至 5（默认 1） > ").strip()
    if mode_in.lower() in ("grid", "grid_a", "grid_b"):
        return grid_console(port_name, mode_in.lower() == "grid_b")
    if mode_in in ("3", "4", "5"):
        lane = input("请输入赛道 A 或 B > ").strip().lower()
        if lane not in ("a", "b"):
            print("未选择赛道，已取消。")
            return
        return grid_console(port_name, lane == "b", full_replay=(mode_in in ("4", "5")), finish=(mode_in == "5"))
    if mode_in not in ("", "1", "2"):
        print("未识别模式。九宫格单测请选择 3。")
        return
    tune_base = (mode_in == "2")
    fixed_base = 400
    if not tune_base:
        b_in = input("请输入固定的基础巡航 PWM（360~480，直接回车默认 400）：").strip()
        if b_in.isdigit():
            fixed_base = int(np.clip(int(b_in), 360, 480))

    dur_in = input("单趟预计跑几秒（用于评分参考，直接回车默认 6 秒）：").strip()
    expected_s = float(dur_in) if dur_in.replace(".", "", 1).isdigit() else 6.0

    # 场景隔离防污染：不同场地/模式分开存档，并自动同步小车模式与左右镜像！
    scene_raw = input(
        "\n请输入当前测试场景标签（防数据干扰，并自动同步小车模式）：\n"
        "  - 室内单独循线测试请输 dorm （自动切为纯循线 FREE_FOLLOW + A_NORMAL）\n"
        "  - 决赛 A 道直接按回车（默认 final，自动切为 FINAL_RACE + A_NORMAL）\n"
        "  - 决赛 B 镜像道请输 final_B （自动切为 FINAL_RACE + 左右镜像 B_MIRROR）\n"
        "  - 九宫格单测输入 grid（左道）或 grid_B（右道），免 ML 评分\n"
        "请输入场景名："
    ).strip()
    if scene_raw.lower() in ("grid", "grid_a", "grid_b"):
        return grid_console(port_name, scene_raw.lower() == "grid_b")
    if scene_raw.lower().startswith("grid"):
        print("九宫格单测请使用 grid 或 grid_B，已取消。")
        return
    scene_tag = "".join(ch for ch in scene_raw if ch.isalnum() or ch in ("_", "-")) or "final"

    tuner = BayesianTuner(tune_base=tune_base, fixed_base=fixed_base)
    history_path = os.path.join(OUT_DIR, f"tuner_history_{scene_tag}.json")
    plot_path = os.path.join(OUT_DIR, f"tuner_progress_{scene_tag}.png")
    history = []

    if os.path.exists(history_path):
        load_in = input(f"\n发现 [{scene_tag}] 历史试车记录 {os.path.basename(history_path)}，是否接着上次继续进化？(y/n，默认 n)：").strip().lower()
        if load_in == "y":
            with open(history_path, "r", encoding="utf-8") as f:
                history = json.load(f)
            for item in history:
                tuner.add_observation(item["params"], item["score"])
            print(f"已加载 [{scene_tag}] 的 {len(history)} 趟历史经验！")
    else:
        print(f"\n将为场景 [{scene_tag}] 新建独立存档：{os.path.basename(history_path)}（不会混入其他场地数据）")

    print(f"\n正在连接 {port_name} (9600 波特率)...")
    car = open_car(port_name)
    print("蓝牙连接成功！提示：发车前请确保小车白线居中压在中间 4 路探头上。")
    if car.sync_scene_config(scene_tag) is False:
        car.close()
        return
    last_log_path = None

    try:
        while True:
            trial_num = len(history) + 1
            cand = tuner.suggest_next()
            best_p, best_s = tuner.get_best()

            print("\n------------------------------------------")
            print(f"【准备第 {trial_num} 趟】机器学习推荐参数：")
            print(f"  Kp={cand['kp']} | Kd={cand['kd']} | Knl(急弯非线性)={cand['knl']} | Kgz(陀螺阻尼)={cand['kgz']} | Base PWM={cand['base']}")
            if best_p is not None:
                print(f"  当前历史最优（{best_s:.2f} 分）：Kp={best_p['kp']} Kd={best_p['kd']} Knl={best_p['knl']} Kgz={best_p['kgz']} Base={best_p['base']}")

            act = input(
                "\n[直接回车] 下发参数并起跑 | [b] 切纯循线/决赛 | [m] 切A/B镜像 | [p] 循环选题 | [138等三位数] 直接选题（全程）\n"
                "[j] 开关60cm捷径 | [k] 弧线/停转过弯 | [f/l/r/0-3] 测电机与陀螺 | [c/x] 校准/对齐X8 | [( / )] 冲刺速度 | [!q] 查参数\n"
                "[t] 存20ms黑匣子 | [a] 最优参数写Flash | [s] 急停 | [q] 退出："
            ).strip().lower()
            if act == "q":
                break
            if re.fullmatch(r"[0-9]{3}", act):
                cfg = car.select_grid(act)
                if cfg:
                    print(f"[已选题] {cfg['raw']}。未发车，决赛模式回车将从起点跑全程。")
                else:
                    print("未选中该题。请用 !q 核对，旧固件可输入 p 循环切换。")
                continue
            if act == "s":
                car.send_cmd("s")
                print("已发送急停指令 s。")
                continue
            if act == "t":
                print("  正在向小车抓取最近 12s 高清 20ms 黑匣子并存盘...")
                got_end, dump_lines = car.dump_raw_trace(idle_timeout_s=1.8, max_total_s=45.0)
                n_frames = len(parse_trace_lines(dump_lines))
                if n_frames == 0 and not dump_lines:
                    print("  [提示] 未收到黑匣子数据（请确认小车已上电且处于停稳状态）。")
                else:
                    saved_path = append_trace_to_log(last_log_path, scene_tag, dump_lines)
                    last_log_path = saved_path
                    tail_note = "" if got_end else "（等待超时，已尽可能保存已收到部分）"
                    print(f"  [已保存] 共 {n_frames} 帧 20ms 黑匣子写入：logs/{os.path.basename(saved_path)}{tail_note}")
                continue
            if act == "!q":
                cfg, lines = car.query_cfg(timeout_s=1.5)
                if lines:
                    for ln in lines:
                        if not ln.startswith("T:") and not ln.startswith("X1..X8"):
                            print(f"  [小车回复] {ln}")
                    if cfg:
                        print(f"  [确认] {cfg['raw']}")
                else:
                    print("  [已发送 !q] 暂未收到回复（请确认小车已上电且处于停稳状态）。")
                continue
            if act.startswith("!h"):
                car.ser.reset_input_buffer()
                car.send_cmd(act.upper() + "\n")
                hit, lines = car.read_lines_until(["HDG START", "HDG REFUSED"], timeout_s=1.5)
                for ln in lines:
                    if not ln.startswith("T:") and not ln.startswith("X1..X8"):
                        print(f"  [小车回复] {ln}")
                if hit and "HDG START" in hit:
                    done_hit, done_lines = car.read_lines_until(["HDG DONE", "HDG ABORT"], timeout_s=5.0)
                    for ln in done_lines:
                        if not ln.startswith("T:") and not ln.startswith("X1..X8"):
                            print(f"  [直行遥测] {ln}")
                    if done_hit:
                        print(f"  [直行自检结果] {done_hit}")
                    else:
                        print("  [提示] 等待 HDG DONE 超时，若仍在运行可发 s 急停。")
                elif not hit:
                    print(f"  [已发送 {act.upper()}] 暂未收到 HDG START/REFUSED 回复。")
                continue
            if act in ("b", "m", "p", "j", "k", "v", "z", "e", "c", "x", "f", "l", "r", "0", "1", "2", "3", "(", ")", "[", "]", "+", "-"):
                car.ser.reset_input_buffer()
                car.send_cmd(act)
                hit, lines = car.read_lines_until(
                    ["CFG ", "ML_PARAM", "VEL_PID", "GYRO", "ENC", "CAL:", "RIGHT", "sprint", "pivot", "straight", "TEST "],
                    timeout_s=1.5,
                )
                if lines:
                    for ln in lines:
                        if not ln.startswith("T:") and not ln.startswith("X1..X8"):
                            print(f"  [小车回复] {ln}")
                    if hit:
                        print(f"  [确认] {hit}")
                else:
                    print(f"  [已发送 {act}] 暂未收到特定回显（可输入 !q 查看当前状态）。")
                if act in ("f", "l", "r", "0", "1", "2", "3"):
                    done_hit, _ = car.read_lines_until(["TEST DONE"], timeout_s=1.2)
                    if done_hit:
                        print(f"  [自检结果] {done_hit}")
                    else:
                        time.sleep(0.2)
                continue
            if act == "a":
                if best_p is None:
                    print("还没有试跑记录，无法写入最优参数。")
                    continue
                ok_set, msg_set = car.set_params(best_p)
                if not ok_set:
                    print(f"下发最优参数失败：{msg_set}")
                    continue
                car.send_cmd("a")
                hit, _ = car.read_lines_until(["SAVED!", "SAVE_FAILED", "SAVE refused"], timeout_s=2.0)
                print(f"写入 Flash 结果：{hit or '未收到回复'}")
                continue

            if act:
                print("未识别的指令，未发车。只有空回车才会启动。")
                continue
            # 下发参数 -> 起跑 -> 自动回收黑匣子 -> 打分进化
            ok_set, msg_set = car.set_params(cand)
            if not ok_set:
                print(f"[下发参数失败] {msg_set}（请确认车处于停车状态并烧录了最新 CODE7_ENC / CODE8_FINAL 固件）")
                continue
            print(f"  [参数就绪] {msg_set}")

            ok_run, msg_run, payload, stop_reason, raw_capture = car.run_and_collect_trace()
            if not ok_run:
                print(f"[未能起跑] {msg_run}（本次不计入失败，摆正小车后再按回车即可）")
                continue

            go_ack = raw_capture.get("go_ack", "")
            is_free_follow = (
                ("NEXT=FREE_FOLLOW" in go_ack)
                or (msg_run == "SUMMARY" and payload.get("total_steps", 0) == 0)
                or ("dorm" in scene_tag.lower() and "NEXT=" not in go_ack)
            )

            if msg_run == "SUMMARY":
                if payload.get("why_name") and payload["why_name"] != "none":
                    stop_reason = payload["why_name"]
                score, info = score_summary(
                    payload,
                    stop_reason_override=stop_reason,
                    expected_duration_s=expected_s,
                    is_free_follow=is_free_follow,
                )
            else:
                score, info = score_trace(
                    payload,
                    stop_reason=stop_reason,
                    expected_duration_s=expected_s,
                    is_free_follow=is_free_follow,
                )

            last_log_path = save_trial_log(scene_tag, trial_num, cand, score, stop_reason, info, raw_capture)
            skip_obs, skip_why = should_skip_observation(
                is_free_follow, stop_reason, info["duration_s"], info.get("dist_m")
            )
            if skip_obs:
                print(
                    f"\n  ⚠️ [无效短跑已忽略] {skip_why}"
                    f"（日志已存盘：logs/{os.path.basename(last_log_path)}，本趟不计入机器学习历史，摆好车按回车即可重测本组参数）"
                )
                continue

            tuner.add_observation(cand, score)
            history.append({
                "trial": trial_num,
                "params": cand,
                "score": score,
                "stop_reason": stop_reason,
                "log_file": os.path.basename(last_log_path),
                "info": info,
            })
            save_history_and_plot(history, history_path, plot_path)

            extra_metric = ""
            if "dist_m" in info:
                extra_metric += f" | 里程={info['dist_m']:.2f}m"
            if (not is_free_follow) and msg_run == "SUMMARY" and payload.get("total_steps", 0) > 0:
                extra_metric += f" | 进度={info['step_progress']}"

            trace_tag = "（含 20ms 高清黑匣子）" if raw_capture.get("trace_lines") else ""
            print(f"\n  ★ 第 {trial_num} 趟自动评分：{score:.2f} 分")
            print(f"     采样={info['samples']}帧 | 时长={info['duration_s']}s | 均速PWM={info['avg_pwm']} | 偏线RMSE={info['pos_rmse']} | 抖动={info['yaw_jitter']}{extra_metric}")
            print(f"     明细：{info['detail']}")
            print(f"     明细日志已存盘：logs/{os.path.basename(last_log_path)}{trace_tag}")
    except KeyboardInterrupt:
        car.send_cmd("s")
        print("\n检测到 Ctrl+C，已发送急停指令 s 并安全退出。")
    finally:
        car.close()
        if history:
            save_history_and_plot(history, history_path, plot_path)
            best_p, best_s = tuner.get_best()
            print(f"\n试车记录与进化曲线已保存至：{plot_path}")
            print(f"历史最高分 ({best_s:.2f}) 参数：{best_p}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="STM32 小车蓝牙在线贝叶斯自动调参器")
    parser.add_argument("--demo", action="store_true", help="离线模拟 15 趟调参闭环用于自检")
    args = parser.parse_args()

    if args.demo:
        run_demo_mode()
    else:
        run_live_mode()
