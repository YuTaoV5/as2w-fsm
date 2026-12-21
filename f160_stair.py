"""AS2-W F160 上楼策略（v453_rlfix_l28_broad_s601 m160）— FSM 侧实现（SIM_ONLY）。

交付包：/home/robot/AS2W-Agent-1218/handoff-F160-r1/（本地 04-部署/交付包/AS2W-v453-F160-SIM_ONLY-r1/）
身份：policy.onnx SHA c7bb0577191692e352d6ef3a21c9a69ccd291ca2acc1cf1577c804dd83ce22fb；
      模型 v453_rlfix_l28_broad_s601 第 160 次更新；SIM_ONLY / motion_gate CLOSED。

合同（contract.json / SIM2REAL.md）：
  * obs [1,342] = 6 帧 × 57（最新帧在前）：gyro*0.25(3) | gravity(3) | cmd (vx,vy,wz) 原始比例(3) |
    leg q - default（轮 q=0）(16) | dq*0.05（含轮）(16) | 上拍**最终应用**动作（摆腿限制后）(16)
  * 初态：复位前动作全 0；首帧复制 6 次。
  * ONNX 输出=最终动作：图内已烘命令盲估计器、腿 EMA 0.6、轮端动作限幅 ±0.7558139535（=0.65 m/s）。
    输出按 [-100,100] 裁剪；**不得再做 EMA/轮 cap**。
  * 摆腿限制：动作应用前若该腿轮-世界法向力之和 < 5 N → thigh 目标 ≤1.20 rad、calf ≥−2.65 rad；
    承重腿不限制；改动后的动作回填历史。训练用接触模长 ≤5 N（与仿真法向和不同，属已声明偏差）。
  * 目标：腿 q_target = default + 0.25*a（全部 12 轴，含 hip）；轮 vel_target = 10*a[12:16] rad/s；
    腿 kp55/kd2、轮 kp0/kd2、effort hip/thigh 60、calf 90、foot 15；轮面上限 0.65 m/s（图内）。
  * 测试闭环：先 30 拍零指令（保持历史），然后 vx 命令（训练 0.30–0.45；默认 0.32）+ **外部航向保持**
    wz = clip(1.0*(yaw_ref - yaw), ±0.6)；成功 = 四轮全部位于顶平台（z > top_h+0.086-0.05 且
    x > first+(n-1)*tread-0.15）连续 0.30 s。
  * 已知未复现：训练 jam_brake=1（fxy=50N, spin=2.5rad/s）未在评测/本实现中模拟（sim_jam_brake=false）；
    不能直接上真机。
"""
from __future__ import annotations

import hashlib
import os

import numpy as np

Q_DEFAULT = np.array([-0.15, 0.60, -1.20, 0.15, 0.60, -1.20,
                      -0.15, 0.60, -1.20, 0.15, 0.60, -1.20, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
LEG_EMA = 0.6
WHEEL_CAP = 0.7558139534883722
WHEEL_R = 0.086
WHEEL_SURFACE_CAP = 0.65
SWING_THIGH_MAX = 1.20
SWING_CALF_MIN = -2.65
LOAD_THR = 5.0
CLIP = 100.0
HISTORY = 6
FRAME = 57
EXPECTED_SHA = "c7bb0577191692e352d6ef3a21c9a69ccd291ca2acc1cf1577c804dd83ce22fb"


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


class F160StairPolicy:
    """obs 342 → ONNX → swing limits → targets (12 leg positions + 4 wheel vel rad/s)."""

    def __init__(self, onnx_path, verify_sha=True):
        for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS",
                  "NUMEXPR_NUM_THREADS", "ORT_NUM_THREADS"):
            os.environ.setdefault(k, "1")
        import onnxruntime as ort
        self.policy_path = str(onnx_path)
        self.sha256 = sha256_file(onnx_path)
        if verify_sha and self.sha256 != EXPECTED_SHA:
            raise ValueError(f"F160 policy.onnx SHA mismatch: {self.sha256} != {EXPECTED_SHA}")
        so = ort.SessionOptions()
        so.intra_op_num_threads = 1
        so.inter_op_num_threads = 1
        so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        self.sess = ort.InferenceSession(self.policy_path, sess_options=so,
                                         providers=["CPUExecutionProvider"])
        self.inp = self.sess.get_inputs()[0].name
        self.out = self.sess.get_outputs()[0].name
        ishape = self.sess.get_inputs()[0].shape
        assert ishape[-1] == 342, ishape
        self.reset()

    def reset(self):
        self.hist = None
        self.last_action = np.zeros(16, dtype=np.float64)
        self.settle_left = 0

    def frame(self, gyro, grav, cmd, q, dq):
        q = np.asarray(q, np.float64)
        dq = np.asarray(dq, np.float64)
        q_obs = q.copy()
        q_obs[12:16] = 0.0
        return np.concatenate([
            np.asarray(gyro, np.float64) * 0.25,
            np.asarray(grav, np.float64),
            np.asarray(cmd, np.float64),                      # cmd scale = 1,1,1
            q_obs - Q_DEFAULT,
            dq * 0.05,
            self.last_action,
        ]).astype(np.float64)

    def act(self, gyro, grav, cmd, q, dq, loads):
        """One policy tick. Returns dict(obs, raw, applied, q_target[12], wheel_target[4])."""
        loads = np.asarray(loads, np.float64).reshape(4)
        fr = self.frame(gyro, grav, cmd, q, dq)
        if self.hist is None:
            hist = np.tile(fr, (HISTORY, 1))
        else:
            hist = np.vstack([fr, self.hist[:HISTORY - 1]])
        obs = hist.reshape(1, -1).astype(np.float32)
        raw = self.sess.run([self.out], {self.inp: obs})[0][0].astype(np.float64)
        a = np.clip(raw, -CLIP, CLIP)
        for k in range(4):
            if loads[k] < LOAD_THR:                          # swing leg (unloaded): soft limits
                j = 3 * k + 1
                a[j] = min(a[j], (SWING_THIGH_MAX - Q_DEFAULT[j]) / 0.25)
                a[j + 1] = max(a[j + 1], (SWING_CALF_MIN - Q_DEFAULT[j + 1]) / 0.25)
        self.hist = hist
        self.last_action = a.copy()
        q_target = Q_DEFAULT[:12] + 0.25 * a[:12]
        wheel_target = 10.0 * a[12:16]
        return dict(obs=obs[0], raw=raw, applied=a.copy(), q_target=q_target,
                    wheel_target=wheel_target)
