"""Reference P3 stair policy wrapper: obs construction + action decode + LowState mapping (numpy only).

Golden reference for the controller implementation (see REAL_ROBOT_INTERFACE_SPEC.md,
PROPRIO_OBS_SPEC.md).  No geometry/map inputs; proprioception + command + history only.
Supports obs_mode "base" (57x6=342) and "u8" (81x6=486; 24 proprio dims per frame).
"""
import numpy as np

# ---- contract constants (contract.py) --------------------------------------
POLICY_ORDER = ["FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
                "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf",
                "FL_foot", "FR_foot", "RL_foot", "RR_foot"]
DDS_ORDER = ["FR_hip", "FR_thigh", "FR_calf", "FL_hip", "FL_thigh", "FL_calf",
             "RR_hip", "RR_thigh", "RR_calf", "RL_hip", "RL_thigh", "RL_calf",
             "FR_foot", "FL_foot", "RR_foot", "RL_foot"]
Q_DEFAULT = np.array([-0.15, 0.60, -1.20, 0.15, 0.60, -1.20,
                      -0.15, 0.60, -1.20, 0.15, 0.60, -1.20], dtype=np.float32)
ACTION_SCALE = 0.25
VEL_SCALE = 10.0
WHEEL_RADIUS_M = 0.086
WHEEL_CAP_MPS = 0.50
WHEEL_VEL_CAP = WHEEL_CAP_MPS / (WHEEL_RADIUS_M * VEL_SCALE)      # 5.814 rad/s
KP_LEG, KD_LEG, KP_WHEEL, KD_WHEEL = 55.0, 2.0, 0.0, 2.0
EFFORT = {"hip": 60.0, "thigh": 60.0, "calf": 90.0, "foot": 15.0}
CLIP_ACTIONS = 100.0
OBS_SCALE = {"ang_vel": 0.25, "dof_pos": 1.0, "dof_vel": 0.05, "lin_vel": 2.0}
CMD_SCALE = np.array([2.0, 2.0, 0.25], dtype=np.float32)
LEG_ALPHA = 0.60
# Option A limits (rad, q space): front strict / rear relaxed
OPTION_A = {"front_swing_thigh": 1.20, "front_swing_calf_min": -2.65,
            "front_stance_thigh": 1.30, "front_stance_calf_min": -2.72,
            "rear_swing_thigh": 1.35, "rear_swing_calf_min": -2.85,
            "rear_stance_thigh": 1.40, "rear_stance_calf_min": -2.90}
# UP-URDF FK constants (as2w_wheelcyl.urdf)
HIP_XY = [(0.2119, 0.06), (0.2119, -0.06), (-0.2119, 0.06), (-0.2119, -0.06)]  # FL,FR,RL,RR
TH_OFF = np.array([0.1054, -0.1054, 0.1054, -0.1054], dtype=np.float32)
LINK, WHEEL_R = 0.212, 0.086
Z0 = -0.45073                        # default-pose wheel-bottom z in body frame
LIFT_THR = 0.025                     # m (U8 lift event; C event uses 3cm -> note)
# protection thresholds (draft; REPLAY-CALIBRATED; see spec §6)
PROTECT = {
    "leg_speed":   {"warn": 7.0, "hard": 9.0},
    "wheel_speed": {"warn": 10.0, "hard": 15.0},
    "wheel_rev":   {"warn_s": 0.5, "hard_s": 2.0},     # HARD needs no-progress/stuck
    "wheel_spin":  {"warn_s": 0.5, "hard_s": 1.5},     # HARD needs no-progress
    "leg_torque":  {"warn_frac": 0.50, "hard_frac": 0.65},   # x EFFORT (hip60/thigh60/calf90)
    "wheel_torque": {"warn": 10.0, "hard": 14.0},      # PD/limit scale (measured ~7 -> lower; calibrate)
    "roll_deg":    {"warn": 12.0, "hard": 25.0, "hard_inst": 35.0},
    "pitch_deg":   {"warn": 25.0, "hard": 40.0},
}


def lowstate_dds_to_policy(q_dds, dq_dds, tau_dds=None):
    """DDS per-motor vector [FR,FL,RR,RL | wheels FR,FL,RR,RL] -> POLICY_ORDER (FL,FR,RL,RR h,t,c + wheels FL,FR,RL,RR)."""
    idx = [DDS_ORDER.index(n) for n in POLICY_ORDER]
    q = np.asarray(q_dds, dtype=np.float32)[idx]
    dq = np.asarray(dq_dds, dtype=np.float32)[idx]
    q[12:16] = 0.0                     # wheel positions are cumulative -> zero in obs
    tau = None if tau_dds is None else np.asarray(tau_dds, dtype=np.float32)[idx]
    return q, dq, tau


def lowstate_typemajor_to_policy(q_tm, dq_tm, tau_tm=None):
    """sensor_q type-major [hip x4, thigh x4, calf x4, wheel x4] (FL,FR,RL,RR within type) -> POLICY_ORDER."""
    q = np.zeros(16, dtype=np.float32); dq = np.zeros(16, dtype=np.float32)
    tau = None if tau_tm is None else np.zeros(16, dtype=np.float32)
    for k in range(4):                 # k = FL,FR,RL,RR
        q[3 * k:3 * k + 3] = [q_tm[k], q_tm[4 + k], q_tm[8 + k]]
        dq[3 * k:3 * k + 3] = [dq_tm[k], dq_tm[4 + k], dq_tm[8 + k]]
        if tau is not None:
            tau[3 * k:3 * k + 3] = [tau_tm[k], tau_tm[4 + k], tau_tm[8 + k]]
    q[12:16] = 0.0
    dq[12:16] = np.asarray(dq_tm, dtype=np.float32)[12:16]
    if tau is not None:
        tau[12:16] = np.asarray(tau_tm, dtype=np.float32)[12:16]
    return q, dq, tau


class P3PolicyRef:
    """One instance per robot; call obs() every 20 ms policy step, then decode(net_out)."""

    def __init__(self, obs_mode="base", history=6):
        self.obs_mode = obs_mode
        self.history = int(history)
        self.frame_dim = 57 + (24 if obs_mode == "u8" else 0)
        self.hist = np.zeros((self.history, self.frame_dim), dtype=np.float32)
        self.last_action = np.zeros(16, dtype=np.float32)     # final applied action
        self.wheel_req = np.zeros(4, dtype=np.float32)        # 10*a_wheel before cap
        self.tl = np.ones(4, dtype=np.float32)                # t_since_lift (s)
        self.tb = np.full(4, 0.5, dtype=np.float32)           # t_since_blocked (s)
        self.bd = np.zeros(4, dtype=np.float32)               # blocked duration (s)
        self.lift_prev = np.zeros(4, dtype=bool)
        self.proprio = np.zeros(24, dtype=np.float32)
        self.first = True

    # ---------------- proprio ----------------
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
        tau_w = np.clip(KD_WHEEL * (u - dq_w) / 15.0, -2.0, 2.0)
        self.proprio = np.concatenate([slip, np.clip(self.bd / 0.5, 0, 2), tau_w,
                                       np.clip(h / 0.10, -0.5, 2.0), self.tl,
                                       np.clip(self.tb / 0.5, 0.0, 1.0)]).astype(np.float32)

    # ---------------- obs ----------------
    def obs(self, gyro, grav, cmd, q_pol, dq_pol, dt=0.02):
        """gyro rad/s (3); grav body projected gravity (3); cmd=(vx, e_yaw, wz) raw; q/dq POLICY_ORDER."""
        if self.obs_mode == "u8":
            self._proprio_step(q_pol, dq_pol, dt)
        dof_err = q_pol.copy()
        dof_err[12:16] = 0.0
        dof_err = dof_err - np.concatenate([Q_DEFAULT, np.zeros(4)])
        frame = np.concatenate([
            np.asarray(gyro, dtype=np.float32) * OBS_SCALE["ang_vel"],
            np.asarray(grav, dtype=np.float32),
            np.asarray(cmd, dtype=np.float32) * CMD_SCALE,
            dof_err,
            dq_pol * OBS_SCALE["dof_vel"],
            self.last_action,
            *([self.proprio] if self.obs_mode == "u8" else []),
        ]).astype(np.float32)
        self.hist[1:] = self.hist[:-1]
        self.hist[0] = frame
        if self.first:
            self.hist[:] = frame
            self.first = False
        return self.hist.reshape(1, -1)

    # ---------------- decode ----------------
    def swing_proxy(self):
        """Deploy swing/stance proxy (no foot force sensor): swing if FK lift >2.5cm OR (|tau_wheel| low & slip low)."""
        h = self.proprio[16:20] * 0.10
        tw = np.abs(self.proprio[8:12]) * 15.0
        slip = np.abs(self.proprio[0:4])
        return (h > 0.025) | ((tw < 3.0) & (slip < 0.15))

    def decode(self, net_out, q_pol, dq_pol=None, swing_proxy=None):
        """net_out [16] (POLICY_ORDER) = **ONNX output** (2026-12-17 21:50: leg EMA alpha=0.6 and
        wheel-action cap (+-0.5813953) are BAKED INTO the ONNX graph; do NOT re-apply EMA/cap here).
        Controller does: ONNX out -> Option A phase soft limits -> final action -> PD.  last_action =
        final action (post Option A).  U8/U10 wheel_req = 10 * ONNX wheel output (post-cap, rad/s).
        swing_proxy: bool[4] per leg (True=swing).  None -> stance limits everywhere (safe default)."""
        a = np.asarray(net_out, dtype=np.float32).reshape(-1).copy()
        # ONNX already: clip(+-100) + leg EMA(0.60*raw + 0.40*prev_last_action) + wheel action cap
        self.wheel_req = a[12:16] * VEL_SCALE                 # 10 * ONNX wheel output (post-cap) for slip/blocked
        # Option A phase soft limits (controller-side; phase proxy from proprioception)
        if swing_proxy is None:
            swing_proxy = np.zeros(4, dtype=bool)   # default stance limits; pass self.swing_proxy() to enable proxy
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
        q_des = np.concatenate([Q_DEFAULT + ACTION_SCALE * a[:12], np.zeros(4)])
        vel_ref = a[12:16] * VEL_SCALE
        # PD (controller layer): tau_leg = 55*(q_des-q) + 2*(0-dq); wheels velocity target vel_ref, kd=2
        dq_use = np.zeros(12, dtype=np.float32) if dq_pol is None else np.asarray(dq_pol, dtype=np.float32)[:12]
        tau_leg = np.clip(KP_LEG * (q_des[:12] - q_pol[:12]) + KD_LEG * (0.0 - dq_use),
                          [-EFFORT["hip"], -EFFORT["thigh"], -EFFORT["calf"]] * 4,
                          [EFFORT["hip"], EFFORT["thigh"], EFFORT["calf"]] * 4)
        return {"q_target": q_des, "vel_target": vel_ref, "tau_leg_pd": tau_leg,
                "action_applied": a, "swing_proxy": np.asarray(swing_proxy, dtype=bool)}


def protect_step(q_pol, dq_pol, tau_leg, tau_wheel, roll_deg, pitch_deg, progress_mps=0.2, stuck_s=0.0):
    """Return list of (level, item, value, threshold).  level in {'WARN','HARD'}; stop/limit only."""
    ev = []
    dq_leg = np.abs(dq_pol[:12]).max()
    if dq_leg > PROTECT["leg_speed"]["hard"]:
        ev.append(("HARD", "leg_speed", dq_leg, PROTECT["leg_speed"]["hard"]))
    elif dq_leg > PROTECT["leg_speed"]["warn"]:
        ev.append(("WARN", "leg_speed", dq_leg, PROTECT["leg_speed"]["warn"]))
    dq_w = np.abs(dq_pol[12:16]).max()
    if dq_w > PROTECT["wheel_speed"]["hard"]:
        ev.append(("HARD", "wheel_speed", dq_w, PROTECT["wheel_speed"]["hard"]))
    elif dq_w > PROTECT["wheel_speed"]["warn"]:
        ev.append(("WARN", "wheel_speed", dq_w, PROTECT["wheel_speed"]["warn"]))
    eff = np.array([EFFORT["hip"], EFFORT["thigh"], EFFORT["calf"]] * 4)
    frac = np.abs(tau_leg) / eff
    if frac.max() > PROTECT["leg_torque"]["hard_frac"]:
        ev.append(("HARD", "leg_torque", float(frac.max()), PROTECT["leg_torque"]["hard_frac"]))
    elif frac.max() > PROTECT["leg_torque"]["warn_frac"]:
        ev.append(("WARN", "leg_torque", float(frac.max()), PROTECT["leg_torque"]["warn_frac"]))
    tw = float(np.abs(tau_wheel).max()) if tau_wheel is not None else 0.0
    if tw > PROTECT["wheel_torque"]["hard"]:
        ev.append(("HARD", "wheel_torque", tw, PROTECT["wheel_torque"]["hard"]))
    elif tw > PROTECT["wheel_torque"]["warn"]:
        ev.append(("WARN", "wheel_torque", tw, PROTECT["wheel_torque"]["warn"]))
    if abs(roll_deg) > PROTECT["roll_deg"]["hard"]:
        ev.append(("HARD", "roll", abs(roll_deg), PROTECT["roll_deg"]["hard"]))
    elif abs(roll_deg) > PROTECT["roll_deg"]["warn"]:
        ev.append(("WARN", "roll", abs(roll_deg), PROTECT["roll_deg"]["warn"]))
    if abs(pitch_deg) > PROTECT["pitch_deg"]["hard"]:
        ev.append(("HARD", "pitch", abs(pitch_deg), PROTECT["pitch_deg"]["hard"]))
    elif abs(pitch_deg) > PROTECT["pitch_deg"]["warn"]:
        ev.append(("WARN", "pitch", abs(pitch_deg), PROTECT["pitch_deg"]["warn"]))
    if stuck_s > 2.0:
        ev.append(("HARD", "stuck", stuck_s, 2.0))
    elif stuck_s > 1.0:
        ev.append(("WARN", "stuck", stuck_s, 1.0))
    return ev


if __name__ == "__main__":
    rng = np.random.default_rng(0)
    for mode, h in (("base", 6), ("u8", 6)):
        p = P3PolicyRef(obs_mode=mode, history=h)
        q = np.concatenate([Q_DEFAULT, np.zeros(4)])
        dq = np.zeros(16, dtype=np.float32)
        gyro = rng.normal(0, 0.1, 3); grav = np.array([0.0, 0.0, -1.0]); cmd = np.array([0.32, 0.0, 0.0])
        for _ in range(8):
            o = p.obs(gyro, grav, cmd, q, dq)
            assert o.shape == (1, 57 * h + (24 * h if mode == "u8" else 0)), o.shape
            net = rng.normal(0, 0.5, 16)
            net[12:16] = np.clip(net[12:16], -WHEEL_VEL_CAP / VEL_SCALE, WHEEL_VEL_CAP / VEL_SCALE)  # ONNX already caps
            out = p.decode(net, q)
            assert out["action_applied"].shape == (16,)
            assert abs(out["vel_target"]).max() <= WHEEL_VEL_CAP + 1e-6
            assert np.allclose(out["vel_target"], 10.0 * net[12:16], atol=1e-6)
        if mode == "u8":
            # default stance lift_fk ~0 (z = -0.45073 +- small); tau_wheel=0
            assert abs(p.proprio[12:16]).max() < 0.1, p.proprio
            # 10cm lift on RL (leg 2): thigh/calf bent to raise wheel
            q2 = q.copy(); q2[6 + 1] -= 0.6; q2[6 + 2] += 1.2
            p2 = P3PolicyRef(obs_mode="u8"); p2._proprio_step(q2, dq)
            assert p2.proprio[16 + 2] > 0.2, p2.proprio[16:20]   # lift_fk RL > 2cm
        print("REF_OK", mode, "obs", o.shape[1])
    # mapping check: DDS -> policy
    qd = np.arange(16, dtype=np.float32) + 1.0
    qp, dqp, taup = lowstate_dds_to_policy(qd, qd, qd)
    assert qp[0] == qd[3] and qp[3] == qd[0]
    assert dqp[12] == qd[13] and dqp[13] == qd[12] and dqp[14] == qd[15] and dqp[15] == qd[14]
    assert qp[12] == 0.0
    qt, dqt, taut = lowstate_typemajor_to_policy(qd, qd, qd)
    assert qt[0] == qd[0] and qt[3] == qd[1] and qt[1] == qd[4] and qt[12] == 0.0 and dqt[12] == qd[12]
    print("MAP_OK")
    print("PROTECT sample:", protect_step(q, dq, np.full(12, 45.0), 16.0, 13.0, 5.0, 0.1))
