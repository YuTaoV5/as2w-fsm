"""P3 楼梯专家（stair expert）策略 — FSM 侧 numpy 参考实现。

来源交付包（2026-12-17，P3 端）：
  /home/robot/as2w-handoff-20261209/deploy-package-p3-20261217/
  - 主推 primary  U11a m40  : policies/p3_stair_u11a_m40/policy.onnx  SHA bcf51c12…（486 obs / 16 act）
  - 备选 fallback U10a m120 : policies/p3_stair_u10a_m120/policy.onnx SHA 5a73c41d…（486 obs / 16 act）
  - 黄金参考：deploy_patch/ref_p3_policy.py（本文件按它逐式移植；仓库副本 tools/p3_stair_ref_policy.py）
  - 规格：docs/p3-stair-handoff-20261217/{README,DEPLOY_EVAL_REPORT,PROPRIO_OBS_SPEC,REAL_ROBOT_INTERFACE_SPEC}.md

能力边界（交付包原文，必须如实）：
  * **上行楼梯专家**（慢速 0.30–0.38 m/s，建议 0.32；straight/heading hold；yaw_ref 为台阶轴）；
    向下/长距离直行/停启/转向 未成（S7/S8/S6 0、下行 0）；不得用于平地行走/下楼梯/转向。
  * 训练合同：riser 0.10–0.20 m、tread 0.30–0.90 m、n 2–9、宽 1.6–4.0 m、μ 0.5–1.1（在分布外会退化，
    如 30 cm 石阶/0.6 m 窄阶）；主推 U11a m40 仍有 空抬/早抬 43/48%、clean 22%、左后 clear 0.9 cm 等未达项。
  * 部署动作：腿 q_target = STAND + 0.25·a（kp55/kd2，effort hip/thigh 60、calf 90、foot 15）；
    轮 vel_target = 10·a rad/s（kp0/kd2，cap ±5.814 rad/s）。**ONNX 输出=最终动作**（腿 EMA α=0.6、
    轮 cap ±0.5813953、clip ±100 已烘入图）；本模块只做 Option A 相位软限位 → PD 目标（不重复 EMA/cap）。
  * 观测 486 = 6 帧 × 81（最新帧在前）：[gyro*0.25(3) | gravity(3) | (vx, e_yaw, wz)·(2,2,0.25)(3) |
    (q−STAND)(16, 轮 q=0) | dq*0.05(16, 轮保留) | last_action=Option A 后最终动作(16) | proprio 24]；
    proprio = [slip4, blocked_dur4, tau_wheel4, lift_fk4, t_since_lift4, t_since_blocked4]（PROPRIO_OBS_SPEC）。
  * 命令：stair 模式 (vx, e_yaw, wz)：vx=command_vx(0.32)、wz=0；e_yaw=clip(wrap(yaw_ref−yaw), ±1.0)。
    开始时 settle 30 步（vx=wz=0，仍做 heading hold），然后以 command_vx 直行。
"""
from __future__ import annotations

import os

import numpy as np

# ---- contract constants (adapted to FSM CANON = FL,FR,RL,RR x hip/thigh/calf + wheels FL,FR,RL,RR)
POLICY_ORDER = ["FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
                "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf",
                "FL_foot", "FR_foot", "RL_foot", "RR_foot"]
Q_DEFAULT = np.array([-0.15, 0.60, -1.20, 0.15, 0.60, -1.20,
                      -0.15, 0.60, -1.20, 0.15, 0.60, -1.20, 0.0, 0.0, 0.0, 0.0], dtype=np.float32)
ACTION_SCALE = 0.25
VEL_SCALE = 10.0
WHEEL_RADIUS_M = 0.086
WHEEL_CAP_MPS = 0.50
WHEEL_VEL_CAP = WHEEL_CAP_MPS / (WHEEL_RADIUS_M * VEL_SCALE)      # 5.814 rad/s
CLIP_ACTIONS = 100.0
OBS_SCALE = {"ang_vel": 0.25, "dof_pos": 1.0, "dof_vel": 0.05}
CMD_SCALE = np.array([2.0, 2.0, 0.25], dtype=np.float32)
HISTORY = 6
BASE_FRAME = 57
PROPRIO_DIM = 24
FRAME_DIM = BASE_FRAME + PROPRIO_DIM          # 81
# Option A limits (rad, q space): front strict / rear relaxed
OPTION_A = {"front_swing_thigh": 1.20, "front_swing_calf_min": -2.65,
            "front_stance_thigh": 1.30, "front_stance_calf_min": -2.72,
            "rear_swing_thigh": 1.35, "rear_swing_calf_min": -2.85,
            "rear_stance_thigh": 1.40, "rear_stance_calf_min": -2.90}
# FK constants (UP-URDF as2w_wheelcyl.urdf; identical to FSM's hip/link geometry)
TH_OFF = np.array([0.1054, -0.1054, 0.1054, -0.1054], dtype=np.float32)
LINK, WHEEL_R = 0.212, 0.086
Z0 = -0.45073
LIFT_THR = 0.025


def wrap_pi(a):
    return float(np.arctan2(np.sin(a), np.cos(a)))


class P3StairPolicy:
    """obs 486 → ONNX → Option A → PD target (16: 12 leg positions + 4 wheel velocity rad/s)."""

    def __init__(self, policy_path, label="U11a m40", history=HISTORY, settle_steps=30,
                 command_vx=0.32):
        for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                  "NUMEXPR_NUM_THREADS", "ORT_NUM_THREADS"):
            os.environ.setdefault(k, "1")
        import onnxruntime as ort
        so = ort.SessionOptions()
        so.intra_op_num_threads = 1
        so.inter_op_num_threads = 1
        so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        self.sess = ort.InferenceSession(str(policy_path), sess_options=so,
                                         providers=["CPUExecutionProvider"])
        self.in_name = self.sess.get_inputs()[0].name
        self.out_names = [o.name for o in self.sess.get_outputs()]
        self.out_name = "action" if "action" in self.out_names else self.out_names[0]
        self.policy_path = str(policy_path)
        self.label = label
        self.history = int(history)
        self.settle_steps = int(settle_steps)
        self.command_vx = float(command_vx)
        self.frame_dim = FRAME_DIM if self.history == HISTORY else BASE_FRAME
        self.reset()

    # ---- state reset (called at entry of P3STAIR; NOT per step)
    def reset(self, yaw_ref=0.0, command_vx=None, settle_steps=None):
        self.yaw_ref = float(yaw_ref)
        if command_vx is not None:
            self.command_vx = float(command_vx)
        if settle_steps is not None:
            self.settle_steps = int(settle_steps)
        self.settle_left = int(self.settle_steps)
        self.hist = np.zeros((self.history, self.frame_dim), dtype=np.float32)
        self.last_action = np.zeros(16, dtype=np.float32)   # final applied action (post Option A)
        self.wheel_req = np.zeros(4, dtype=np.float32)      # 10 * ONNX wheel output (post-cap)
        self.tl = np.ones(4, dtype=np.float32)              # t_since_lift (s)
        self.tb = np.full(4, 0.5, dtype=np.float32)         # t_since_blocked (s)
        self.bd = np.zeros(4, dtype=np.float32)             # blocked duration (s)
        self.lift_prev = np.zeros(4, dtype=bool)
        self.proprio = np.zeros(24, dtype=np.float32)
        self.first = True

    # ---- proprio (24) — mirror of ref_p3_policy.P3PolicyRef._proprio_step / PROPRIO_OBS_SPEC
    def _proprio_step(self, q_pol, dq_pol, dt=0.02):
        dq_w = dq_pol[12:16]
        u = self.wheel_req
        slip = np.clip((u - dq_w) / VEL_SCALE, -2.0, 2.0)
        blocked = (u > 0.5) & (dq_w < 0.5 * u) & ((u - dq_w) > 0.25)
        self.bd = np.where(blocked, np.minimum(self.bd + dt, 1.0), 0.0)
        self.tb = np.where(blocked, 0.0, np.minimum(self.tb + dt, 0.5))
        qh, qt, qc = q_pol[0:12:3], q_pol[1:12:3], q_pol[2:12:3]
        z = TH_OFF * np.sin(qh) - LINK * np.cos(qt) - LINK * np.cos(qt + qc) - WHEEL_R * np.cos(qh)
        h = np.clip(z - Z0, -0.05, 0.20)
        lift_now = h >= LIFT_THR
        lift_ev = lift_now & ~self.lift_prev
        self.tl = np.where(lift_ev, 0.0, np.minimum(self.tl + dt, 1.0))
        self.lift_prev = lift_now
        tau_w = np.clip(2.0 * (u - dq_w) / 15.0, -2.0, 2.0)      # KD_WHEEL=2
        self.proprio = np.concatenate([slip, np.clip(self.bd / 0.5, 0, 2), tau_w,
                                       np.clip(h / 0.10, -0.5, 2.0), self.tl,
                                       np.clip(self.tb / 0.5, 0.0, 1.0)]).astype(np.float32)

    def swing_proxy(self):
        """Phase proxy (deploy): swing if FK lift > 2.5 cm OR (|tau_wheel| low & |slip| low)."""
        h = self.proprio[16:20] * 0.10
        tw = np.abs(self.proprio[8:12]) * 15.0
        slip = np.abs(self.proprio[0:4])
        return (h > LIFT_THR) | ((tw < 3.0) & (slip < 0.15))

    # ---- obs: 6x81 newest first
    def make_obs(self, gyro, grav, cmd, q, dq, dt=0.02):
        q = np.asarray(q, np.float32)
        dq = np.asarray(dq, np.float32)
        self._proprio_step(q, dq, dt)
        dof_err = q.copy()
        dof_err[12:16] = 0.0
        dof_err = dof_err - Q_DEFAULT
        frame = np.concatenate([
            np.asarray(gyro, np.float32) * OBS_SCALE["ang_vel"],
            np.asarray(grav, np.float32),
            np.asarray(cmd, np.float32) * CMD_SCALE,
            dof_err,
            dq * OBS_SCALE["dof_vel"],
            self.last_action,
            self.proprio,
        ]).astype(np.float32)
        self.hist[1:] = self.hist[:-1]
        self.hist[0] = frame
        if self.first:
            self.hist[:] = frame
            self.first = False
        return self.hist.reshape(1, -1)

    def act(self, obs):
        out = self.sess.run([self.out_name], {self.in_name: np.asarray(obs, np.float32)})[0]
        return np.asarray(out, np.float64).reshape(-1)[:16].astype(np.float32)

    # ---- decode: ONNX (final action) -> Option A -> PD target
    def decode(self, net_out, q, dq=None, swing_proxy=None):
        a = np.asarray(net_out, np.float32).reshape(-1).copy()
        a = np.clip(a, -CLIP_ACTIONS, CLIP_ACTIONS)          # idempotent (graph clips ±100)
        self.wheel_req = a[12:16] * VEL_SCALE               # 10 * ONNX wheel output (post-cap)
        if swing_proxy is None:
            swing_proxy = self.swing_proxy()
        for k in range(4):
            front = k < 2
            sw = bool(swing_proxy[k])
            th_max = (OPTION_A["front_swing_thigh"] if sw else OPTION_A["front_stance_thigh"]) if front \
                else (OPTION_A["rear_swing_thigh"] if sw else OPTION_A["rear_stance_thigh"])
            ca_min = (OPTION_A["front_swing_calf_min"] if sw else OPTION_A["front_stance_calf_min"]) if front \
                else (OPTION_A["rear_swing_calf_min"] if sw else OPTION_A["rear_stance_calf_min"])
            a_cap_th = (th_max - Q_DEFAULT[3 * k + 1]) / ACTION_SCALE
            a_cap_ca = (ca_min - Q_DEFAULT[3 * k + 2]) / ACTION_SCALE
            a[3 * k + 1] = min(a[3 * k + 1], a_cap_th)
            a[3 * k + 2] = max(a[3 * k + 2], a_cap_ca)
        self.last_action = a.copy()
        q_des = Q_DEFAULT.copy()
        q_des[:12] = Q_DEFAULT[:12] + ACTION_SCALE * a[:12]
        target = np.concatenate([q_des[:12], a[12:16] * VEL_SCALE]).astype(np.float32)
        return target, a
