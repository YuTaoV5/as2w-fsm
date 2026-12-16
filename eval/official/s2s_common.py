"""Isaac vs MuJoCo 曲线对比 —— 公共常量与 obs/动作换算（两侧严格一致）。

★ 2026-11-26 修正版（按专家复核意见）：
  1) 动作**不再**先裁到 ±1。Isaac 的 `JointAction.process_actions` 是：
         processed = raw * scale + offset
         if clip: processed.clamp_(clip_lo, clip_hi)     ← 裁的是**目标**，不是动作
     我们的 clip 配置是 ±100（等于不裁）。先裁 ±1 会把轮速目标从 ~48 压到 5 rad/s。
  2) 线速度/角速度的参考系分开处理（见 s2s_mujoco.read_state 的注释）。

来源（实测导出，2026-11-26）：
  sim_dt=0.005  decimation=4  policy_dt=0.02  → 50 Hz
  关节顺序 = [FL,FR,RL,RR] × [hip,thigh,calf,foot]（**每腿交错**，资产/观测/动作统一用这个）
  动作顺序 = [FL,FR,RL,RR] × [hip,thigh,calf] 然后 4 个轮

观测 57 维：
  0:3    base_ang_vel_b        × 0.25
  3:6    projected_gravity_b
  6:9    velocity_commands (vx, vy, wz)
  9:25   joint_pos_rel_without_wheel   （12 腿相对默认角；4 轮置 0）
  25:41  joint_vel             × 0.05  （16 个，含轮）
  41:57  last_action

PD（Isaac ActuatorCfg 实测）：
  腿   kp=55 kd=2.0  effort 60/60/90
  轮   kp=0  kd=2.0  effort 15
"""

import numpy as np

# ---------------- 时间 ----------------
SIM_DT = 0.005
DECIMATION = 4
POLICY_DT = SIM_DT * DECIMATION
POLICY_HZ = 1.0 / POLICY_DT

# ---------------- 关节 ----------------
LEGS = ("FL", "FR", "RL", "RR")
JOINTS3 = ("hip", "thigh", "calf")
WHEEL = "foot"

LEG_JOINT_NAMES = [f"{l}_{j}" for l in LEGS for j in JOINTS3]
WHEEL_JOINT_NAMES = [f"{l}_{WHEEL}" for l in LEGS]
ALL_JOINT_NAMES = LEG_JOINT_NAMES + WHEEL_JOINT_NAMES

# MuJoCo XML 的关节顺序（每腿交错）
MJ_JOINT_NAMES = [f"{l}_{j}" for l in LEGS for j in (JOINTS3 + (WHEEL,))]
ALL2MJ = [MJ_JOINT_NAMES.index(n) for n in ALL_JOINT_NAMES]

# ---------------- 默认站姿 ----------------
HIP = 0.15
DEFAULT_Q = {}
for l in LEGS:
    DEFAULT_Q[f"{l}_hip"] = -HIP if l in ("FL", "RL") else +HIP
    DEFAULT_Q[f"{l}_thigh"] = 0.60
    DEFAULT_Q[f"{l}_calf"] = -1.20
    DEFAULT_Q[f"{l}_foot"] = 0.0
DEFAULT_Q_ARR = np.array([DEFAULT_Q[n] for n in ALL_JOINT_NAMES], dtype=np.float64)

# ---------------- 动作 scale / clip ----------------
ACT_SCALE = np.array([0.125 if j == "hip" else 0.25
                      for l in LEGS for j in JOINTS3], dtype=np.float64)
WHEEL_ACT_SCALE = 5.0
# ★ Isaac 的 clip 作用在 processed target 上，配置为 ±100（等于不裁）
ACTION_TARGET_CLIP = 100.0

# ---------------- PD ----------------
KP_LEG = 55.0
KD_LEG = 2.0
KP_WHEEL = 0.0
KD_WHEEL = 2.0
EFFORT_LEG = np.array([60.0 if j in ("hip", "thigh") else 90.0
                       for l in LEGS for j in JOINTS3], dtype=np.float64)
EFFORT_WHEEL = 15.0

# ---------------- 观测 scale ----------------
OBS_ANG_VEL_SCALE = 0.25
OBS_JOINT_VEL_SCALE = 0.05

# ---------------- 命令 / 场景 ----------------
SCENARIOS = {
    "zero": (0.0, 0.0, 0.0),
    "fwd_vx": (0.8, 0.0, 0.0),
    "right_vy": (0.0, 0.45, 0.0),
    "yaw_wz": (0.0, 0.0, 0.8),
}
SCEN_LABEL_CN = {
    "zero": "零指令（站立）",
    "fwd_vx": "直线前进 vx=+0.8",
    "right_vy": "侧移 vy=+0.45",
    "yaw_wz": "原地转向 wz=+0.8",
}

# ---------------- 初始状态 ----------------
BASE_WORLD_Z = 0.45          # 两侧**完全相同**（2026-11-26：之前差 5 mm）
WHEEL_R = 0.086


def initial_perturb(run: int, amp: float = 0.03):
    """每次 run 的确定性初始扰动（两侧用完全相同的一份）。"""
    rng = np.random.RandomState(1000 + run)
    return {"q_scale": 1.0 + rng.uniform(-amp, amp, size=16),
            "z_off": float(rng.uniform(-0.002, 0.002))}


# ---------------- 时长 ----------------
DURATION_S = 3.0
N_STEPS = int(round(DURATION_S / POLICY_DT))
SETTLE_S = 0.4
N_SETTLE = int(round(SETTLE_S / POLICY_DT))


def build_obs(q16, dq16, ang_vel_b, grav_b, cmd, prev_action):
    q = np.asarray(q16, dtype=np.float64)
    dq = np.asarray(dq16, dtype=np.float64)
    q_rel = q - DEFAULT_Q_ARR
    q_rel[12:16] = 0.0                      # joint_pos_rel_without_wheel
    obs = np.concatenate([
        np.asarray(ang_vel_b, dtype=np.float64) * OBS_ANG_VEL_SCALE,
        np.asarray(grav_b, dtype=np.float64),
        np.asarray(cmd, dtype=np.float64),
        q_rel,
        dq * OBS_JOINT_VEL_SCALE,
        np.asarray(prev_action, dtype=np.float64),
    ])
    assert obs.shape == (57,), obs.shape
    return obs.astype(np.float32)


def decode_action(a16):
    """动作 16 -> (12 腿位置目标, 4 轮速度目标)。

    ★ 与 Isaac `JointAction.process_actions` 完全一致：
          target = raw * scale + offset
          target = clamp(target, ±100)        (配置值，等于不裁)
    **不要**先把动作裁到 ±1 —— 那会把轮速目标从 ~48 压到 5 rad/s。
    """
    a = np.asarray(a16, dtype=np.float64)
    q_tgt = DEFAULT_Q_ARR[:12] + a[:12] * ACT_SCALE
    q_tgt = np.clip(q_tgt, -ACTION_TARGET_CLIP, ACTION_TARGET_CLIP)
    dq_tgt = a[12:16] * WHEEL_ACT_SCALE
    dq_tgt = np.clip(dq_tgt, -ACTION_TARGET_CLIP, ACTION_TARGET_CLIP)
    return q_tgt, dq_tgt


def pd_torque(q_leg12, dq_leg12, q_tgt12, dq_wheel4, dq_tgt4):
    """公式估算的 PD 力矩（16 维，ALL 顺序）。仅作参考，实际执行以引擎记录为准。"""
    tau_leg = KP_LEG * (q_tgt12 - q_leg12) + KD_LEG * (0.0 - dq_leg12)
    tau_leg = np.clip(tau_leg, -EFFORT_LEG, EFFORT_LEG)
    tau_wheel = KP_WHEEL * 0.0 + KD_WHEEL * (dq_tgt4 - dq_wheel4)
    tau_wheel = np.clip(tau_wheel, -EFFORT_WHEEL, EFFORT_WHEEL)
    return np.concatenate([tau_leg, tau_wheel])


def R_from_quat_wxyz(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def proj_gravity_from_quat_wxyz(quat):
    return -R_from_quat_wxyz(quat).T @ np.array([0.0, 0.0, 1.0])


def ang_vel_body_from_quat_wxyz(quat, omega_world):
    return R_from_quat_wxyz(quat).T @ np.asarray(omega_world, dtype=np.float64)


if __name__ == "__main__":
    print("ALL_JOINT_NAMES:", ALL_JOINT_NAMES)
    print("MJ_JOINT_NAMES :", MJ_JOINT_NAMES)
    print("ALL2MJ         :", ALL2MJ)
    print("DEFAULT_Q_ARR  :", np.round(DEFAULT_Q_ARR, 3))
    print("N_STEPS/N_SETTLE:", N_STEPS, N_SETTLE)
    # 验证 decode_action 不再先裁 ±1
    a = np.full(16, 9.64)
    q_t, dq_t = decode_action(a)
    print(f"raw action 全 = 9.64 -> 轮 dq_tgt = {np.round(dq_t, 3)}  (期望 48.2，不应被压到 5)")
    o = build_obs(DEFAULT_Q_ARR, np.zeros(16), np.zeros(3),
                  proj_gravity_from_quat_wxyz((1, 0, 0, 0)), (0, 0, 0), np.zeros(16))
    print("obs[3:6] 直立:", np.round(o[3:6], 4), " shape:", o.shape)
