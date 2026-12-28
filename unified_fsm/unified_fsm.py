"""AS2-W 合一模型 FSM — F160 原生仿真环境 + 老 FSM 地形，独立版 (SIM_ONLY).

独立于老 `as2w_fsm.py`：机器人/物理 = **F160 交付环境资产**（`env/robot.xml` + `env/meshes/` +
`harness_mj.py` 的 plant/合同；27.512 kg、5 ms implicitfast/elliptic/impratio10、原生 affine PD、
armature .01、frictionloss .5/.15、圆柱+STL 轮）；**地形 = 老 FSM 世界**（`env/legacy/as2w_scene.xml`：
平地/沙/泥/水/碎石/圆锥/障碍/旧石阶/实验室楼梯/台阶 B、C/宽踏面/长楼梯/斜坡全部保留，box/摩擦/
材料/灯光/视角相机原样；见 `env/world.py`、`env/world_f160.xml`）。不导入老 `as2w_fsm.py`。

行走版本 proprio_r1 + post-getup 权重重接，默认 HIM-P9500-D05 student_048 (D05-048)。只使用操作者输入、机身角速度、重力投影、
关节位置与速度、策略历史。世界位姿和接触数据仅供复位、显示与离线诊断。
F160 保留图内 EMA 和轮速上限，移除图外接触限位。独立评估，不沿用旧运动分数。

**状态**：
  READY         : lane 重置后的初始态——冻结在 F160 标准 reset 姿态（H.DEFAULT_POS+RESET_Z，不推进
                  物理）。等待不改变起步状态（F160 对起始姿态敏感）；`v`/`2`/`W` 开始走；`0`→PASSIVE；
                  `R`/lane 键→重新 READY。
  FLATWALK      : v449 合一模型（平地/转向/倒车/横移/坡/下楼梯；零杆会停/保持）。
  F160WALK      : F160 合一模型（上楼/直行；30 拍 settle；零杆不停）。
  FACTORY_STAND : 动态站定（H.DEFAULT_POS，腿 kp200/kd4，轮 kd2）。走行中 `8`/O 进入；平台实测稳。
                  **从 STAND 不能直接再走**：先 `R`/lane 键回 READY，再 `2`/`v`/W。`0`→PASSIVE。
  PASSIVE       : 零力矩阻尼；F160WALK/FLATWALK/FACTORY_STAND 中 upright<0.53 自动进入；自动起身受静稳检查保护：
                  `R`/lane 键回 READY。
  保护：upright<0.53 → PASSIVE（本体可观测保护，无场景数据）。

**按键**：
  W/S/A/D/Q/E = stick vx+1.2/−0.8, vy±0.4, wz±0.8（v449 原能力；F160 只取 vx≥0→×0.45，vy/wz 不送）
  space = 松杆（v454/v449 零杆保持/刹停；F160 直连零杆仍前移 ~0.47 m/s，不是停车）
  2 / □ = v454 合一模型（READY 开始 / F160WALK 中切回 / FLATWALK 中无操作）
  v / 手柄 △ = F160 直连模型（READY 开始 / FLATWALK 中切入 / F160WALK 中→FACTORY_STAND）
  手柄（evdev，自动识别 DualSense/通用；**不使用 R3**）：□=v454  △=F160  ○=站定  ×=松杆  Select=PASSIVE
  Start=重置当前 lane  L1/R1=上一/下一 lane  D-pad ←/→=lane，↑=循环权重(w3L_2000→w3L_3500→w3L_4000→w3L_7000→A500)，↓=spawn  L2=精细×0.4
  （R3/L3/R2 不使用；没有 R3 的手柄也能用 △ 切 F160；--no-gamepad / --gamepad-dev / --gamepad-debug）
  `c` / `C`（手柄 `PS`/Guide）= 切换视角：**跟随狗头（默认）**：狗头在画面底部中央、镜头在狗后、
  方位角=狗头 yaw（平滑跟随转向）；**自由视角**：鼠标拖拽/滚轮环绕（原 overview，lookat 跟狗头）。
  `--view chase|free` 设初始视角。仅 GUI 生效（headless/script 无相机）。
  8/O = FACTORY_STAND；0/Select = PASSIVE；R = 重置当前 lane → READY
  1=spawn 3=flat 4=lab 5=wide 6=long 7=flightB 9=flightC g=stones（用户显式选起点重置，不是自动对正）
  无场景自动逻辑：无 approach 对正/居中、无楼梯/地形识别、无自动接管、无自动停顶、无世界坐标门控；
  `step()` 只读按键/摇杆、upright、时间与策略自身 obs；lane 表只在显式 reset_lane/--list-lanes 使用。
"""
import argparse
import csv
import json
import math
import os
import select
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
ENV_DIR = ROOT / "env"
MODEL_DIR = ROOT / "models"
F160_POLICY = MODEL_DIR / "f160_v453" / "policy.onnx"
V449_POLICY = MODEL_DIR / "v449" / "v449.onnx"
# 2026-12-22: adopt deploy_k1012_m120_20261222_DRY_RUN_ONLY package's model subtree.
# deploy tree/models/k1012_m120/policy.onnx == provider v454r2.onnx (same f4e580e7... bytes; unified wrapper model).
V454_POLICY = MODEL_DIR / "k1012_m120" / "policy.onnx"           # deploy package 主模型 k1012_m120 (f4e580e7…; == v454r2)
V454_OLD_POLICY = MODEL_DIR / "v454_r2" / "v454r2.onnx"          # previous v454 r2 (up = v453 F160) -- fallback / A-B
W2_SOUP75_POLICY = MODEL_DIR / "w2_soup75" / "policy.onnx"       # W2.1 soup75 unified student (W2 contract; for FSM test)
K1012_NATIVE_POLICY = MODEL_DIR / "k1012_m120" / "native_policy.onnx"   # provider reference native stair policy (b8258567...)
sys.path.insert(0, str(ENV_DIR))

import mujoco  # noqa: E402
import onnxruntime as ort  # noqa: E402
import harness_mj as H  # noqa: E402
from world import LANES, LANE_KEYS, WORLD_XML, build_world, lane_top  # noqa: E402
from v12_getup import V12Getup
from pp5_pilot import PP5Pilot   # AS2W_RL_v12_SIM rc2 righting controller (replaces S8 fast getup; torch/lib loaded lazily)
from anymotion_single import run_anymotion_mode   # in-process single-window AnyMotion mode (old AS2-W plant as a library)

CTRL_DT = 0.02
DEFAULT_LANE = "spawn"
# ---- camera (GUI): chase (default) keeps the robot at bottom-center and camera azimuth = robot yaw;
#      free = old orbit view (mouse drag/scroll; lookat follows robot).  Toggle with key C / gamepad PS.
VIEW_CHASE = dict(ahead=0.75, zoff=0.42, dist=3.2, elev=-27.0, tau=0.09)
VIEW_MODES = ("chase", "free")


def chase_camera_state(base, yaw, yaw_s=None, dt=0.02):
    """Pure helper (no sim/world state): chase-camera params for robot base (x,y,z) & body yaw (rad).
    MuJoCo free-camera azimuth: az=0 puts the camera at -x looking +x (behind a yaw=0 robot),
    so azimuth = degrees(robot yaw) == camera sits behind the robot and looks along its heading.
    yaw_s is smoothed on the circle (shortest angle) with time constant tau; lookat is placed
    ahead of the robot (+forward*ahead, +zoff) so the robot body sits at the bottom-center (~80% down)."""
    if yaw_s is None:
        yaw_s = float(yaw)
    dy = math.atan2(math.sin(yaw - yaw_s), math.cos(yaw - yaw_s))
    yaw_s = float(yaw_s + dy * min(1.0, max(0.0, float(dt)) / VIEW_CHASE["tau"]))
    look = (float(base[0]) + VIEW_CHASE["ahead"] * math.cos(yaw_s),
            float(base[1]) + VIEW_CHASE["ahead"] * math.sin(yaw_s),
            float(base[2]) + VIEW_CHASE["zoff"])
    return dict(azimuth=math.degrees(yaw_s), elevation=VIEW_CHASE["elev"], distance=VIEW_CHASE["dist"],
                lookat=look, yaw_s=yaw_s)


class TickLogger:
    """Per-tick CSV logger for GUI (gamepad raw axes/command/buttons + stick + sim telemetry + camera).

    One row per 20 ms control tick (plus pad button actions that arrived in that tick).  This is
    the "手柄数据 + 仿真数据" session log; written ONLY for display/logging (never read by control).
    """
    cols = ["wall_time", "sim_t", "dt_loop", "state", "prev_state", "model", "lane",
            "x", "y", "z", "yaw", "upright", "tilt", "vx", "vy",
            "cmd_vx", "cmd_vy", "cmd_wz", "stick_vx", "stick_vy", "stick_wz",
            "pad_connected", "src", "pad_vx", "pad_vy", "pad_wz",
            "ax_lx", "ax_ly", "ax_rx", "ax_l2", "pad_actions",
            "view_mode", "cam_az", "cam_el", "cam_dist", "router_up", "settle_left"]

    def __init__(self, path):
        self.path = os.path.abspath(str(path))
        self.f = open(self.path, "w", newline="", encoding="utf-8")
        self.w = csv.writer(self.f, lineterminator="\n")
        self.w.writerow(self.cols)
        self.f.flush()
        self.rows = 0
        self.state_counts = {}
        self.actions = []
        self.pad_ticks = 0
        self.first_wall = None
        self.last_wall = None
        self.last = {}

    def write(self, **v):
        self.w.writerow([v.get(c, "") for c in self.cols])
        self.rows += 1
        st = str(v.get("state", ""))
        self.state_counts[st] = self.state_counts.get(st, 0) + 1
        for a in str(v.get("pad_actions", "")).split(";"):
            if a:
                self.actions.append(a)
        if v.get("src") == "pad":
            self.pad_ticks += 1
        if self.first_wall is None:
            self.first_wall = v.get("wall_time", "")
        self.last_wall = v.get("wall_time", "")
        self.last = v
        if self.rows % 10 == 0:
            self.f.flush()

    def summary(self):
        last = self.last or {}
        st = " ".join("%s:%d" % (k, n) for k, n in self.state_counts.items())
        acts = " ".join(self.actions) if self.actions else "(no pad buttons)"
        return ("rows=%d  wall %s..%s  sim_t=%s  state_counts={%s}  pad_ticks=%d  pad_actions=[%s]  end=(%s,%s,%s) up=%s model=%s lane=%s" % (
            self.rows, self.first_wall, self.last_wall, last.get("sim_t", ""), st, self.pad_ticks, acts,
            last.get("x", ""), last.get("y", ""), last.get("z", ""), last.get("upright", ""), last.get("model", ""), last.get("lane", "")))

    def close(self):
        try:
            self.f.flush()
            self.f.close()
        except Exception:
            pass
        print("[log] wrote %d rows -> %s" % (self.rows, self.path), flush=True)


DEFAULT_MODEL = "him_p9500_d05"     # 2026-12-28: 默认 = HIM-P9500-D05 r01 joint01 student_048（D05-048；HIM342 342→16；HOLD/SIM_ONLY 研究权重，不可真机）；j=w3L_2000；旧默认 w3L_2000 仍 j / --model w3l_2000
FWD_MAX = 1.20            # DEFAULT: flat branch is NOT speed-limited (full W 1.2 = v449 range -> vx ~1.00 m/s). Stairs: use slow mode z (x0.5 -> vx 0.60) / gamepad L2 (x0.4 -> 0.48) / --fwd-max 0.80. (K1012 full W 1.2 on stairs tilt-stops; probe: .80/.85 straight OK, .90 long / 1.0 lab+wide+long / 1.2 all fail)
SLOW_SCALE = 0.5          # keyboard z / --slow: scales stick x0.5 (v454/v454_old/v449 FLATWALK only; vx 1.2->0.60 = validated stair timing)
F160_FWD_MAX = 0.45       # F160 direct: full W -> vx 0.45 (contract stair range 0.30-0.45)
CONTROL_REVISION = "proprio_r1+post_getup_reattach"
POST_GETUP_RESUME_TICKS = 15   # 0.30 s FACTORY_STAND settle before auto re-attach (non-F160; F160 waits for forward stick)
SETTLE_TICKS = 30
STAND_KP = 200.0
STAND_KD = 4.0
WALK_KP = 55.0
WALK_KD = 2.0
TILT_PASSIVE = 0.53
CONTRACT = "stair_r1_cmd1"
F160_SHA = "c7bb0577191692e352d6ef3a21c9a69ccd291ca2acc1cf1577c804dd83ce22fb"
V449_SHA = "1bda23a21beb179b3a28e1770e628b147499a34728cf5be2cecead9548f9f8de"
V454_SHA = "f4e580e7f91d2120b90413b4ac7c8f99e819cfb02bb372f9482e44a72c8571c2"          # K1012 m120 diagnostic v454r2
V454_OLD_SHA = "259d841fa0066bfa4d33ea91a97419793c35b6deb094bdbedc27c43cc201c9ee"      # previous v454r2 (v453 up)
K1012_NATIVE_SHA = "b82585670cb6a33ea575550f4268789aaa0675b3fd0f87fcdbf6f5f404c4e017"  # K1012 m120 native policy.onnx
W2_SOUP75_SHA = "9040254257b6d64e3108e05c19c22f9cec41141f4eb1f34ba760b315c7a0d31c"     # W2.1 soup75 ONNX (A/B kept)
W2_C2_50_POLICY = MODEL_DIR / "w2_c2_50" / "policy.onnx"         # W2.4 C2_50 unified (SIM_ONLY research; current W2 test weight)
W2_C2_50_SHA = "bac33a7282e2188cc81c1e013a1db9451d7fa29af2be353f9bd45818538b3ae1"     # W2.4 C2_50 ONNX
W2_CTRL_200_POLICY = MODEL_DIR / "w2_ctrl_200" / "policy.onnx"   # W2.5 S1 control arm stage-200 (SIM_ONLY research)
W2_CTRL_200_SHA = "6526562a5915bd00f02f58b1d963a04acf22d6ed9e75608b251bcb13eb432fa3"     # W2.5 s1ctrl_200 ONNX
# ---- W3.2-long (2026-12-25 delivery; same W2 342/16 contract: 6x57 history, no memory, leg .25 / wheel 10, clip 100, 50/200 Hz, legs 55/2, wheels kd2)
W3L_2000_POLICY = MODEL_DIR / "w3l_2000" / "policy.onnx"       # W3.2-long checkpoint 2000 (balanced first choice; checkpoint-only SIM_ONLY candidate)
W3L_2000_SHA = "2a3d1023148b4a3053ad43f117733d8d05897317d4afddb4612c745e4e0414d7"
W3L_3500_POLICY = MODEL_DIR / "w3l_3500" / "policy.onnx"       # W3.2-long checkpoint 3500 (A108/B/probe strongest alternate)
W3L_3500_SHA = "bc5edeed2a522e9fb5eb7cbdd619f5a3344a593f1fccfad09ee3ea9627696431"
W3L_4000_POLICY = MODEL_DIR / "w3l_4000" / "policy.onnx"       # W3.2-long r05 checkpoint 4000 deployment candidate (wheel target +-12 rad/s required)
W3L_4000_SHA = "fa9a9491d35f3f309edf9784f542fa6dd35d2f9d42031657838e668311453b0c"
W3L_7000_POLICY = MODEL_DIR / "w3l_7000" / "policy.onnx"       # W3.2-r07 arm w3N checkpoint 7000 (low-speed stair special; NO-CLAMP wheel contract)
W3L_7000_SHA = "e0a94a81c9540cf2943172ad3b81b391bfbbb1c693ea676aa0fec2ac0293a54a"
R09A_500_POLICY = MODEL_DIR / "r09a_500" / "policy.onnx"       # W3.2-r09A arm w3Q checkpoint 500 (Stage A recovery; NO-CLAMP wheel contract)
R09A_500_SHA = "ae525a6fbf2cbbcf1f36dffde12c66d00bee8684bbd2c677b81cc887247df51e"
HIM_P9500_POLICY = MODEL_DIR / "him_p9500_dag2" / "policy.onnx"   # HIM-P9500-D01-dag2: P1_500 HIMLoco + P9500 teacher distillation (SIM_ONLY research)
HIM_P9500_SHA = "a3d905fe53510bc7b20bff75b20860e3a9031bba5b77106ba2ac10395b1792e0"
HIM_D04_POLICY = MODEL_DIR / "him_p9500_d04" / "policy.onnx"   # HIM-P9500-D04 joint01 student_032 (raw, not avg_032): P1_500 HIM342 + P9500/D03/fsall16 joint distillation (SIM_ONLY/HOLD)
HIM_D04_SHA = "0a7eb83504e6b73931fd5341a6c07c129be17c956f0062a702c1a055827c0c82"
HIM_D05_POLICY = MODEL_DIR / "him_p9500_d05" / "policy.onnx"   # HIM-P9500-D05 r01 joint01 student_048 (D04 + down-slope turning curriculum; round48; HOLD/SIM_ONLY)
HIM_D05_SHA = "66fcab5664429aeb29d26491719085cb98f61d79eb709939cf3034b74f83fe75"
HIM_D03_POLICY = MODEL_DIR / "him_p9500_d03" / "ppo_0100.onnx"   # D03 long01 ppo_0100 (PP5 slow expert; SHA 019d7961…; only used inside PP5 composite)
HIM_D03_SHA = "019d7961bfbebf8695783c17157790829dfc5f57635ddbe5f2e3bc85e0def25b"
HIM_MODELS = ("him_p9500_dag2", "him_p9500_d04", "him_p9500_d05")   # same verified HIM342 342->16 runtime contract; D01-dag2 / D04-student_032 / D05-student_048 are weights only
PP5_MODEL = "him_d04_pp5"   # HIM-D04-032-PP5 composite: high=D04 s032, stable=D01 dag2, slow=D03 ppo_0100; shared history; pp5.py exact
HIM_FWD_MAX = 0.80          # HIMLoco command envelope: flat 27 endpoints vx in {-0.8,0,+0.8}; training terrain vx .38..80
HIM_REV_MAX = 0.80
HIM_VY_MAX = 0.40           # vy in {-0.4,0,+0.4}
HIM_WZ_MAX = 1.00           # wz in {-1,0,+1} (actual yaw response lower; see 0.62 vs target 0.90)
W3_WEIGHT_CYCLE = ("w3l_2000", "w3l_3500", "w3l_4000", "w3l_7000", "r09a_500", "him_p9500_dag2", "him_p9500_d04", "him_p9500_d05", "him_d04_pp5")   # gamepad D-pad up cycles this order (W3 x4 + A500 + HIM-D01 + HIM-D04 + HIM-D05 + PP5)
WHEEL_CTRL_LIMIT = 12.0       # r05 W3L 2000/3500/4000 + legacy: wheel target clamp +-12 rad/s
WHEEL_CTRL_NOCLAMP = 1000.0   # r07 W3N_7000 + r09A w3Q_500: no-clamp (== max |10*clip(a,+/-100)|); ctrllimited=False
W3_FWD_MAX = 0.70          # W3.2 trained flat envelope: vx +-0.70 (full W -> +0.70); W3_REV_MAX=0.70 (full S -> -0.70)
W3_REV_MAX = 0.70
W3_VY_MAX = 0.40           # W3.2 flat vy +-0.40
W3_WZ_MAX = 0.90           # W3.2 flat wz +-0.90
W2_FWD_MAX = 1.20         # W2 direct (c2_50 / soup75): full W -> vx 1.20; z slow x0.5 -> 0.60; C2_50 eval lab/long 6/6 at 1.0/1.2
LEG_EFFORT = {"hip": 60.0, "thigh": 60.0, "calf": 90.0, "foot": 15.0}
FLAT_DEFAULT = H.DEFAULT_POS.copy()
V449_LIMITS = np.array([1.20, 0.40, 0.80])
V449_LIMITS_LO = np.array([-0.80, -0.40, -0.80])
V449_RATIO = np.array([0.5, 1.0, 1.0] * 4 + [0.5] * 4, np.float32)
V449_SCALE = 0.25
V449_WHEEL_SCALE = 10.0
V449_CLIP = 100.0
V449_ACCEL = (4.0, 3.0, 6.0)
V449_DECEL = (5.0, 3.0, 6.0)
V449_FALL_GZ = -0.53


def sha256_file(path):
    import hashlib
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_mem_policy(path):
    """v449: obs[1,342] + memory[1,4] -> action[1,16] + next_memory[1,4] (old FSM com.policy_mem contract)."""
    for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS", "ORT_NUM_THREADS"):
        os.environ.setdefault(k, "1")
    so = ort.SessionOptions()
    so.intra_op_num_threads = 1
    so.inter_op_num_threads = 1
    so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    sess = ort.InferenceSession(str(path), sess_options=so, providers=["CPUExecutionProvider"])
    ins = [i.name for i in sess.get_inputs()]
    outs = [o.name for o in sess.get_outputs()]
    on = "obs" if "obs" in ins else ins[0]
    mn = "memory" if "memory" in ins else ins[1]
    an = "action" if "action" in outs else outs[0]
    nn = "next_memory" if "next_memory" in outs else outs[1]

    def run(obs, mem):
        r = sess.run([an, nn], {on: np.asarray(obs, np.float32), mn: np.asarray(mem, np.float32)})
        return np.asarray(r[0], np.float32)[0], np.asarray(r[1], np.float32)[0]

    return run


def contact_scan_all_terrain(sim):
    """Wheel/leg/base contacts against ALL non-robot bodies (world + static terrain bodies).

    The old terrain keeps stairs/ramps in static child bodies, so harness `contact_scan`
    (body 0 only) would miss every stair contact -> F160 swing-load soft limits would fire on
    all four legs (old-FSM bug).  Robot-vs-robot self contacts are excluded (like harness).
    Returns the same tuple as StrictRunner.contact_scan: loads(4), knee(4), thigh(4), base_c, wall_hit.
    """
    m, d = sim.model, sim.data
    robot = set(int(b) for b in sim.body_id.values())
    LEG_P = ("FL", "FR", "RL", "RR")
    foot = {int(sim.body_id["%s_foot" % l]): i for i, l in enumerate(LEG_P)}
    calf = {int(sim.body_id["%s_calf" % l]): i for i, l in enumerate(LEG_P)}
    thigh = {int(sim.body_id["%s_thigh" % l]): i for i, l in enumerate(LEG_P)}
    base = int(sim.body_id["base_link"])

    def scan():
        loads = np.zeros(4); knee = np.zeros(4, bool); thighf = np.zeros(4, bool)
        base_c = 0.0; wall_hit = False
        for c in range(d.ncon):
            con = d.contact[c]
            b1 = int(m.geom_bodyid[con.geom1]); b2 = int(m.geom_bodyid[con.geom2])
            if b1 in robot and b2 in robot:
                continue
            if b1 in robot:
                rb, tg = b1, con.geom2
            elif b2 in robot:
                rb, tg = b2, con.geom1
            else:
                continue
            f = float(d.efc_force[con.efc_address]) if con.efc_address >= 0 else 0.0
            gn = sim.geom_name.get(int(tg), "") or ""
            if "wall" in gn or gn.startswith("bnd_"):
                wall_hit = True
            if rb in foot:
                loads[foot[rb]] += f
            elif rb in calf:
                knee[calf[rb]] = True
            elif rb in thigh:
                thighf[thigh[rb]] = True
            elif rb == base:
                base_c += f
        return loads, knee, thighf, base_c, wall_hit

    return scan


class V449Pilot:
    """v449 合一模型 (AS2W-Y23-SIM v449-L28-D6 soft-gate; raw graph + memory 4; wheel kd1)."""

    def __init__(self, sim, policy):
        self.sim = sim
        self.policy = policy
        self.reset()


    def reset(self):
        self.hist = None
        self.memory = np.zeros(4, np.float32)
        self.last_raw = np.zeros(16, np.float32)
        self.shaped = np.zeros(3)
        self.last_action = np.zeros(16, np.float32)

    def step(self, cmd):
        goal = np.asarray(cmd, dtype=float).copy()
        for i in range(3):
            delta = goal[i] - self.shaped[i]
            speeding = (self.shaped[i] * goal[i] >= 0.0 and abs(goal[i]) > abs(self.shaped[i]))
            rate = V449_ACCEL[i] if speeding else V449_DECEL[i]
            self.shaped[i] += float(np.clip(delta, -rate * CTRL_DT, rate * CTRL_DT))
        gyro, grav, _dof, _dq = self.sim.parts()
        q = self.sim.get_q(); dq16 = self.sim.get_dq()
        qrel = q - FLAT_DEFAULT; qrel[12:] = 0.0
        fcmd = self.shaped.copy()
        frame = np.concatenate([gyro * 0.25, grav, fcmd, qrel, dq16 * 0.05, self.last_raw]).astype(np.float32)
        if self.hist is None:
            self.hist = [frame.copy() for _ in range(6)]
        else:
            self.hist = [frame.copy()] + self.hist[:5]
        obs = np.concatenate(self.hist)
        raw, mem = self.policy(obs[None, :], self.memory[None, :])
        raw = np.asarray(raw, np.float32).reshape(-1)[:16]
        self.last_raw = raw
        self.last_action = raw.copy()
        self.memory = np.asarray(mem, np.float32).reshape(-1)[:4]
        scaled = np.clip(raw * V449_RATIO, -V449_CLIP, V449_CLIP)
        leg = FLAT_DEFAULT[:12] + V449_SCALE * scaled[:12]
        wheel = V449_WHEEL_SCALE * scaled[12:]
        leg_t = FLAT_DEFAULT.copy(); leg_t[:12] = leg
        wheel_t = np.zeros(16); wheel_t[12:] = wheel
        self.sim.apply_targets(leg_t, wheel_t)
        self.sim.step(4)
        return leg_t, wheel_t


def _norm_model(m):
    """Normalize model aliases. W3.2-long shares the W2 342/16 direct contract (no memory)."""
    m = str(m).lower()
    if m in ("f160", "v", "f160walk"):
        return "f160"
    if m in ("v449", "v449walk"):
        return "v449"
    if m in ("v454_old", "v454old", "v454r2_old"):
        return "v454_old"
    if m in ("soup75", "w2soup75", "w2_soup75", "soup75walk"):
        return "soup75"
    if m in ("c2_50", "c2", "c2_50walk", "w2c2", "w2c2_50", "w2c2_50walk"):
        return "c2_50"
    if m in ("ctrl_200", "ctrl200", "ctrl_200walk", "s1ctrl", "s1ctrl_200", "s1ctrl_200walk", "w2ctrl", "w2ctrl_200", "w2", "w2walk"):
        return "ctrl_200"
    if m in ("w3l_2000", "w3_2000", "w3l2000", "w3l", "w3", "w3l_2000walk", "w3_2000walk", "j"):
        return "w3l_2000"
    if m in ("w3l_3500", "w3_3500", "w3l3500", "w3l_3500walk", "w3_3500walk", "k"):
        return "w3l_3500"
    if m in ("w3l_4000", "w3_4000", "w3l4000", "w3l_4000walk", "w3_4000walk", "l"):
        return "w3l_4000"
    if m in ("w3l_7000", "w3_7000", "w3l7000", "w3l_7000walk", "w3_7000walk", "w3n_7000", "w3n7000", "w3n_7000walk", "i"):
        return "w3l_7000"
    if m in ("r09a_500", "r09a500", "r09_500", "w3q_500", "w3q500", "w3q_500walk", "a500", "a500walk", "w3a500", "r09a_500walk", "p"):
        return "r09a_500"
    if m in ("him_p9500_dag2", "him_p9500", "him9500", "p9500", "dag2", "d01", "him_p9500_d01", "him-p9500-d01-dag2", "him", "h"):
        return "him_p9500_dag2"
    if m in ("him_p9500_d04", "him_d04", "himd04", "d04", "student_032", "student032", "d04_student_032", "d04-student-032", "him-p9500-d04-student-032", "him-p9500-d04", "y"):
        return "him_p9500_d04"
    if m in ("him_d04_pp5", "him_d04_032_pp5", "him-d04-032-pp5", "him_d04_student_032_pp5", "pp5", "d04_pp5", "him_pp5", "him-pp5", "t"):
        return "him_d04_pp5"
    if m in ("him_p9500_d05", "him_d05", "himd05", "d05", "student_048", "student048", "d05_student_048", "him-p9500-d05-student-048", "him-p9500-d05", "r01", "x"):
        return "him_p9500_d05"
    return "v454"


class F160DirectPilot(H.ExpertPilot):
    """Keep the exported action, including baked EMA and wheel cap."""
    def act(self, cmd):
        return super().act(cmd, postprocess=False)


class W2Pilot:
    """W2.1 soup75 / W2.4 C2_50 / W2.5 ctrl_200 / W3.2-long student pilot (W2 contract v1, SIM_ONLY): 342 obs (6x57 newest first) -> 16 act (no memory).

    W2 contract: command obs scaled [2.0, 2.0, 0.25]; leg target = default + 0.25*action; wheel dq = 10*action;
    leg_action_alpha = 1.0 (no EMA); no wheel cap; no soft limits; action clip +-100; last_action = previous clipped
    raw student action; history reset duplicates first frame, last_action zeros.  Gains: legs kp55/kd2, wheels kp0/kd2.
    """
    def __init__(self, sim, onnx_path):
        import onnxruntime as ort
        self.sim = sim
        self.c = H.Contract(name="w2_soup75_w1", obs_mode="342", cmd_scale=(2.0, 2.0, 0.25), vel_scale=10.0,
                            kd_wheel=2.0, leg_scale=H.LEG_SCALE_STAIR.copy(), leg_action_alpha=1.0,
                            wheel_action_cap=None, soft_limits=None, wheel_feedback=True, legacy_loads=False,
                            wheel_ctrlrange=12.0)
        self.obs = H.OwnObserver(self.c)
        so = ort.SessionOptions(); so.intra_op_num_threads = 1
        self.sess = ort.InferenceSession(str(onnx_path), so, providers=["CPUExecutionProvider"])
        self.inp = self.sess.get_inputs()[0].name
        self.reset()

    def reset(self):
        self.obs.reset()
        self.last_a = np.zeros(16)

    def act(self, cmd):
        obs = self.obs.build(self.sim.parts(), np.asarray(cmd, float))
        raw = self.sess.run(None, {self.inp: obs.astype(np.float32)})[0][0].astype(np.float64)   # OwnObserver.build -> (1,342)
        a = np.clip(raw, -H.CLIP_ACTIONS, H.CLIP_ACTIONS)
        leg_t = self.sim.default.copy()
        leg_t[:12] = self.sim.default[:12] + self.c.leg_scale * a[:12]
        wheel_t = np.zeros(16); wheel_t[12:] = self.c.vel_scale * a[12:]
        self.obs.set_last_action(a)      # W1 contract: previous applied raw student action
        self.last_a = a
        return dict(a=a, leg_target=leg_t, wheel_vel=wheel_t)

    def step(self, cmd):
        out = self.act(cmd)
        self.sim.apply_targets(out["leg_target"], out["wheel_vel"])
        self.sim.step(4)
        return out


HUD_MODEL_LABELS = {
    "w3l_2000": "W3L_2000",
    "w3l_3500": "W3L_3500",
    "w3l_4000": "W3L_4000  [deploy cand.]",
    "w3l_7000": "W3N_7000  [r07 no-clamp]",
    "r09a_500": "A500  [r09A w3Q no-clamp]",
    "him_p9500_dag2": "HIM-P9500-D01-dag2  [SIM_ONLY]",
    "him_p9500_d04": "HIM-P9500-D04 student_032  [SIM_ONLY/HOLD]",
    "him_p9500_d05": "HIM-P9500-D05 student_048  [default/SIM_ONLY/HOLD]",
    "him_d04_pp5": "HIM-D04-032-PP5  [SIM_ONLY/HOLD]",
    "v454": "v454  [K1012]",
    "v454_old": "v454_old",
    "v449": "v449",
    "f160": "F160 direct",
    "ctrl_200": "ctrl_200  [W2.5]",
    "c2_50": "c2_50  [W2.4]",
    "soup75": "soup75  [W2.1]",
}


def hud_model_label(model):
    """Human-readable current model name for the on-screen viewer overlay (HUD)."""
    return HUD_MODEL_LABELS.get(str(model), str(model))


def build_hud_texts(model, state, lane, cmd=(0.0, 0.0, 0.0), upright=1.0, z=0.0, t=0.0, phase="", armed_model=""):
    """On-screen viewer overlay text boxes (MuJoCo Handle.set_texts): current MODEL top-left (large),
    STATE/LANE top-right, switch hint or post-getup re-attach info bottom-left, cmd/pose bottom-right."""
    FS = mujoco.mjtFontScale
    GP = mujoco.mjtGridPos
    st = str(state) + ((" / " + str(phase)) if phase else "") + "   LANE " + str(lane)
    hint = ("AUTO-GETUP  re-attach armed -> %s   (0/Select cancels)" % armed_model) if armed_model else \
           "SWITCH  j=2000  k=3500  l=4000  i=7000  p=A500  h=HIM-D01  y=D04-032  x=D05-048  t=PP5   |   D-pad up = cycle"
    return [
        (FS.mjFONTSCALE_250, GP.mjGRID_TOPLEFT, "MODEL  %s" % hud_model_label(model), ""),
        (FS.mjFONTSCALE_150, GP.mjGRID_TOPRIGHT, "STATE  %s" % st, ""),
        (FS.mjFONTSCALE_150, GP.mjGRID_BOTTOMLEFT, hint, ""),
        (FS.mjFONTSCALE_150, GP.mjGRID_BOTTOMRIGHT,
         "cmd  %+.2f / %+.2f / %+.2f   up %.2f  z %.2f  t %.1fs" % (
             float(cmd[0]), float(cmd[1]), float(cmd[2]), float(upright), float(z), float(t)), ""),
        (FS.mjFONTSCALE_150, GP.mjGRID_TOP,
         "ANYMOTION  F / R2+R3  →  同窗口 AnyMotion 模式 [AS2-W plant]  (Y+1..104+Enter  R2+←/→ 选动作  R2+↑/↓ 家族  R2+L2/R3 播  R2+L3 预览  F/Esc 返回)", ""),
    ]


class UnifiedFSM:
    """合一模型 FSM（v449 + F160；F160-native 环境 + 老 FSM 地形；无场景自动逻辑）。"""

    def __init__(self, lane=DEFAULT_LANE, model=DEFAULT_MODEL, fwd_max=FWD_MAX, f160_fwd_max=F160_FWD_MAX,
                 stand_kp=STAND_KP, stand_kd=STAND_KD,
                 f160_policy=None, v449_policy=None, v454_policy=None, v454_old_policy=None,
                 w2_policy=None, w2_fwd_max=W2_FWD_MAX, c2_policy=None, ctrl200_policy=None,
                 w3l_2000_policy=None, w3l_3500_policy=None, w3l_4000_policy=None, w3l_7000_policy=None, r09a_500_policy=None,
                 him_p9500_policy=None, him_d04_policy=None, him_d05_policy=None, him_d03_policy=None, him_fwd_max=HIM_FWD_MAX, w3_fwd_max=W3_FWD_MAX, world_path=None, verify_sha=True):
        if verify_sha:
            for path, want in (((f160_policy or F160_POLICY), F160_SHA), (v449_policy or V449_POLICY, V449_SHA),
                               (v454_policy or V454_POLICY, V454_SHA), (v454_old_policy or V454_OLD_POLICY, V454_OLD_SHA),
                               (K1012_NATIVE_POLICY, K1012_NATIVE_SHA), (w2_policy or W2_SOUP75_POLICY, W2_SOUP75_SHA),
                               (c2_policy or W2_C2_50_POLICY, W2_C2_50_SHA), (ctrl200_policy or W2_CTRL_200_POLICY, W2_CTRL_200_SHA),
                               (w3l_2000_policy or W3L_2000_POLICY, W3L_2000_SHA), (w3l_3500_policy or W3L_3500_POLICY, W3L_3500_SHA),
                               (w3l_4000_policy or W3L_4000_POLICY, W3L_4000_SHA), (w3l_7000_policy or W3L_7000_POLICY, W3L_7000_SHA),
                               (r09a_500_policy or R09A_500_POLICY, R09A_500_SHA), (him_p9500_policy or HIM_P9500_POLICY, HIM_P9500_SHA),
                               (him_d04_policy or HIM_D04_POLICY, HIM_D04_SHA), (him_d05_policy or HIM_D05_POLICY, HIM_D05_SHA),
                               (him_d03_policy or HIM_D03_POLICY, HIM_D03_SHA)):
                got = sha256_file(str(path))
                if got != want:
                    raise RuntimeError("policy SHA mismatch %s: %s != %s" % (path, got, want))
        build_world()
        self.sim = H.StrictRunner(str(world_path or WORLD_XML), H.CONTRACTS[CONTRACT])
        self.sim.contact_scan = contact_scan_all_terrain(self.sim)   # terrain is in static child bodies
        self.f160 = F160DirectPilot(self.sim, str(f160_policy or F160_POLICY), self.sim.contract)
        self.v449 = V449Pilot(self.sim, load_mem_policy(str(v449_policy or V449_POLICY)))
        # v454 (K1012 m120 diagnostic wrapper): same v449 interface/graph/wrapper; flat/down branch = v449 unchanged,
        # up-stairs branch = K1012 m120 native policy (b8258567...), replacing the old v453 F160 up branch.
        # diagnostic_only: wrapper evaluated with v454 FSM wheel kd1 (K1012 training is wheel kd2 -> NOT training-equivalent).
        self.v454 = V449Pilot(self.sim, load_mem_policy(str(v454_policy or V454_POLICY)))
        # previous v454 r2 (up = v453 F160) kept for fallback / A-B comparison via --model v454_old
        self.v454_old = V449Pilot(self.sim, load_mem_policy(str(v454_old_policy or V454_OLD_POLICY)))
        # W2.1 soup75 unified student (direct 342->16, W2 contract, no memory) -- for FSM test; SIM_ONLY, not a candidate
        self.w2 = W2Pilot(self.sim, str(w2_policy or W2_SOUP75_POLICY))
        self.c2 = W2Pilot(self.sim, str(c2_policy or W2_C2_50_POLICY))   # W2.4 C2_50 (same W2 contract)
        self.ctrl200 = W2Pilot(self.sim, str(ctrl200_policy or W2_CTRL_200_POLICY))   # W2.5 S1 control arm stage-200
        self.w3_2000 = W2Pilot(self.sim, str(w3l_2000_policy or W3L_2000_POLICY))   # W3.2-long w3L_2000 (W2 342/16 contract)
        self.w3_3500 = W2Pilot(self.sim, str(w3l_3500_policy or W3L_3500_POLICY))   # W3.2-long w3L_3500
        self.w3_4000 = W2Pilot(self.sim, str(w3l_4000_policy or W3L_4000_POLICY))   # W3.2-long r05 w3L_4000 (deployment candidate)
        self.w3_7000 = W2Pilot(self.sim, str(w3l_7000_policy or W3L_7000_POLICY))   # W3.2-r07 w3N_7000 (low-speed stair special; no-clamp)
        self.a500 = W2Pilot(self.sim, str(r09a_500_policy or R09A_500_POLICY))     # W3.2-r09A w3Q_500 (Stage A recovery; no-clamp)
        self.p9500 = W2Pilot(self.sim, str(him_p9500_policy or HIM_P9500_POLICY))  # HIM-P9500-D01-dag2 (HIM342 342->16; measured wheel dq; no-clamp)
        self.d04 = W2Pilot(self.sim, str(him_d04_policy or HIM_D04_POLICY))        # HIM-P9500-D04 student_032 (same HIM342 contract; distinct weight)
        self.d05 = W2Pilot(self.sim, str(him_d05_policy or HIM_D05_POLICY))        # HIM-P9500-D05 r01 student_048 (D04 + down-slope turning curriculum; same contract)
        self.d03 = W2Pilot(self.sim, str(him_d03_policy or HIM_D03_POLICY))        # D03 long01 ppo_0100 (PP5 slow expert; never selected directly)
        self.pp5 = PP5Pilot(self.sim, self.d04, self.p9500, self.d03)              # HIM-D04-032-PP5 composite (shared history = d04.obs)
        self.w2_fwd_max = float(w2_fwd_max)
        self.him_fwd_max = float(him_fwd_max)
        self.w3_fwd_max = float(w3_fwd_max)
        # V12 RL getup (AS2W_RL_v12_SIM rc2; replaces S8 fast in GETUP).  V12Getup is created lazily on the first
        # getup (imports torch + selected.pt + builds/loads control12_fsm.so on the FSM F160 world).
        self.v12 = None
        self._getup_saved_dt = None
        self.getup_hold_ok = 0.0
        self.getup_hold_t = 0.0
        self.getup_stop_printed = False
        self.last_getup = {}
        self.getup_metrics = dict(peak=0., speed=0., wheel_speed=0., over=0., clip=0, steps=0, fault='', unload=False,
                                  retry=0, phase='', elapsed=0.0, hold=0.0, stable=0, remaining=20.0,
                                  wheel_peak=0.0, hold_disp=0.0, xy_speed=0.0, body_rate=0.0, first_stable=0.0)
        self.fwd_max = float(fwd_max)
        self.f160_fwd_max = float(f160_fwd_max)
        self.stand_kp = float(stand_kp)
        self.stand_kd = float(stand_kd)
        m = str(model).lower()
        self.model = _norm_model(model)
        self.stick = np.zeros(3)
        self.slow = False                 # keyboard z / --slow: x0.5 for v454/v454_old/v449 (stairs). F160 direct ignores it.
        self.last_cmd = (0.0, 0.0, 0.0)   # last command sent to the policy (logging only)
        self.state = "READY"
        self.lane = lane
        self.settle_left = 0
        # post-getup weight re-attach (auto getup only): remember which walking weight fell, then re-enter it after FS.
        self.resume_model = None
        self.getup_auto = False
        self.resume_after_getup = False
        self.resume_ready_ticks = 0
        self.t = 0.0
        self.falls = 0
        self.n_passive_guard = 0
        self._last_hint = -9.0
        self.reset_lane(lane, quiet=True)

    # ------------------------------------------------------------ body-observable helpers
    def _upright(self):
        return float(-self.sim.parts()[1][2])

    def _yaw(self):
        return float(self.sim.yaw())

    def _set_gains(self, kind):
        """kind: 'stand' | 'v449' | 'f160'.  Legs: contract 55/2 (or 200/4 for stand); wheels: kd1 v449 / kd2 F160."""
        leg_kp, leg_kd = (self.stand_kp, self.stand_kd) if kind == "stand" else (WALK_KP, WALK_KD)
        for n in H.LEGS:
            aid = self.sim.aid[n]
            self.sim.model.actuator_gainprm[aid, 0] = leg_kp
            self.sim.model.actuator_biasprm[aid, 1] = -leg_kp
            self.sim.model.actuator_biasprm[aid, 2] = -leg_kd
            self.sim.model.actuator_forcerange[aid] = [-LEG_EFFORT[n.split("_")[-1]], LEG_EFFORT[n.split("_")[-1]]]
        wkd = 1.0 if kind in ("v449", "v454") else 2.0
        for n in H.WHEELS:
            aid = self.sim.aid[n]
            self.sim.model.actuator_gainprm[aid, 0] = wkd
            self.sim.model.actuator_biasprm[aid, 1] = 0.0
            self.sim.model.actuator_biasprm[aid, 2] = -wkd

    def _apply_stand(self):
        """Dynamic stand: DEFAULT_POS held with stiff legs kp200/kd4, wheels kd2 -> 0."""
        self.sim.apply_targets(H.DEFAULT_POS.copy(), np.zeros(16))
        self.sim.step(4)

    def _apply_passive(self):
        """Zero PD torque: targets = current joint angles, wheel velocity 0."""
        self.sim.apply_targets(self.sim.get_q(), np.zeros(16))
        self.sim.step(4)

    # ------------------------------------------------------------ explicit user reset / state transitions
    def reset_lane(self, name, yaw_deg=None, quiet=False):
        """Explicit user reset to a lane start (NOT automatic alignment/detection). READY = frozen reset pose."""
        self.pending_fall=None
        self.manual_pending=False
        self.auto_used=False
        self.resume_model=None
        self.getup_auto=False
        self.resume_after_getup=False
        self.resume_ready_ticks=0
        if name not in LANES:
            raise KeyError("unknown lane %r (lanes: %s)" % (name, ",".join(LANES)))
        if self.state == "GETUP":
            self._leave_getup()
        g = LANES[name]
        yaw = float(g.get("yaw", 0.0)) if yaw_deg is None else float(yaw_deg)
        self.sim.reset(x=float(g["x0"]), y=float(g["y0"]), z=H.RESET_Z, yaw=math.radians(yaw))
        # StrictRunner.reset does not clear ctrl / solver warmstart -> make resets order-independent
        try:
            d = self.sim.data
            d.ctrl[:] = 0.0
            d.qacc[:] = 0.0
            d.qacc_warmstart[:] = 0.0
            d.qfrc_applied[:] = 0.0
            d.xfrc_applied[:] = 0.0
            d.time = 0.0
            mujoco.mj_forward(self.sim.model, d)
            # mj_forward seeds warmstart from qacc, which depends on the actuator gains active at
            # reset time (READY fresh: 55/2; after a walk: stand 200/4).  Zero it AFTER forward so
            # every reset (fresh or reused FSM) starts the first mj_step from the same solver state.
            d.qacc_warmstart[:] = 0.0
        except Exception:
            pass
        self.f160.reset()
        self.v449.reset()
        self.v454.reset()
        self.v454_old.reset()
        self.w2.reset()
        self.c2.reset()
        self.ctrl200.reset()
        self.p9500.reset()
        self.d04.reset()
        self.d05.reset()
        self.d03.reset()
        self.pp5.reset()
        self.lane = name
        self._set_wheel_limit("default")   # reset to READY -> default +-12 clamp; w3l_7000/r09a_500 re-apply no-clamp in _enter_walk
        self.state = "READY"
        self.settle_left = 0
        self.stick[:] = 0.0
        if not quiet:
            print("[lane] %s start=(%.2f,%.2f) yaw=%+.1f state=READY (frozen F160 reset pose; 2/v/W to walk)" % (
                name, g["x0"], g["y0"], yaw), flush=True)

    # ------------------------------------------------------------ V12 RL getup (AS2W_RL_v12_SIM rc2; replaces S8 fast; SIM_ONLY)
    def _enter_getup(self, why="key u"):
        """V12 RL getup (AS2W_RL_v12_SIM rc2 / arm w3Q_500 line) on the FSM F160 world (SIM_ONLY).

        Replaces S8 fast.  V12 = selected.pt residual policy (82->12, gated off in fixed righting phases 1..4)
        + righting Controller (FOLD/SIDE/RIGHT1-3/RISE/SETTLE/HOLD, retry<=2) + compliance.npz + policy_v10.npz
        Landing + 800 Hz local loop (control12_fsm.so on the FSM's own world_f160.xml/--world and current lane
        terrain; qfrc_applied; 30/30/40/4 Nm, 6/15 rad/s, 0.010 rad guards).  Policy 25 Hz / 40 ms; FSM GETUP
        ticks 20 ms and V12 advances every other tick.  Success = V12 50x40 ms stable (phase 7 HOLD, up>.96,
        z>.365, joint dev<.3, qd<1, wheel<1) -> FACTORY_STAND; hard protect / exhausted / 20 s -> PASSIVE.
        READY / already-upright FACTORY_STAND with up>.90 does NOT run V12 (V12 fold phase would fold a standing
        robot): it goes directly to FACTORY_STAND.
        """
        if self.state == "PASSIVE" and self.pending_fall is not None and why != "guard settled":
            # Manual confirmation during the guard delay must not skip braking.
            self.manual_pending = True
            return
        up0 = self._upright()
        if self.state in ("READY", "FACTORY_STAND") and up0 > 0.90:
            self.getup_auto = False
            self.resume_after_getup = False
            self.resume_ready_ticks = 0
            self.pending_fall = None
            if self.state == "READY":
                print("[getup] already upright (READY up=%.2f) -> FACTORY_STAND; V12 getup not needed" % up0, flush=True)
                self._enter_stand("READY upright")
            else:
                print("[getup] already in FACTORY_STAND (up=%.2f); V12 getup not needed" % up0, flush=True)
            return
        was_getup = (self.state == "GETUP")
        self.getup_auto = (why == "guard settled")
        self.resume_after_getup = False
        self.resume_ready_ticks = 0
        self.pending_fall = None
        self.getup_metrics = dict(peak=0., speed=0., wheel_speed=0., over=0., clip=0, steps=0, fault='', unload=False,
                                  retry=0, phase='', elapsed=0.0, hold=0.0, stable=0, remaining=20.0,
                                  wheel_peak=0.0, hold_disp=0.0, xy_speed=0.0, body_rate=0.0, first_stable=0.0)
        self.getup_hold_ok = 0.0; self.getup_hold_t = 0.0; self.last_getup = {}
        if self._getup_saved_dt is None:
            self._getup_saved_dt = float(self.sim.model.opt.timestep)
        if self.v12 is None:
            self.v12 = V12Getup(H=500, lag=8)      # V12 main: 20 s horizon, 10 ms command lag (C/D10 validated)
        try:
            self.v12.reset(self.sim)               # full qpos(23)/qvel(22) + FSM world xml + lane terrain
        except Exception as ex:
            print("[getup] V12 init failed: %s -> PASSIVE" % ex, flush=True)
            try:
                self.v12.close()
            except Exception:
                pass
            self.v12 = None
            self.state = "PASSIVE"
            self.pending_fall = None
            self.auto_used = True
            return
        self.state = "GETUP"
        self.stick[:] = 0.0
        self.settle_left = 0
        if was_getup:
            print("[getup] V12 restart (%s)" % why, flush=True)
        else:
            print("[model] -> V12 RL getup GETUP (%s)  [AS2W_RL_v12_SIM rc2: selected.pt 82->12 residual + righting phases FOLD/SIDE/RIGHT1-3/RISE/SETTLE/HOLD + control12_fsm 800Hz local loop (qfrc; 30/30/40/4 Nm, 6/15 rad/s, 0.010 rad guards) + compliance V12 (.12/.69/5 Nm); policy 25Hz/40ms x 32x1.25ms; FSM F160 world & actual lane terrain; 20s, retry<=2; replaces S8 fast; SIM_ONLY, not real-robot cleared]" % why, flush=True)

    def _leave_getup(self):
        """Restore FSM dt/gains after V12 GETUP; keep the last mirrored qpos/qvel (stand continues from there)."""
        print("[V12_METRICS]", self.getup_metrics, flush=True)
        if self._getup_saved_dt is not None:
            self.sim.model.opt.timestep = float(self._getup_saved_dt)
            self._getup_saved_dt = None
        self.sim.data.ctrl[:] = 0.0
        self.sim.data.qfrc_applied[:] = 0.0
        self.sim.data.qacc_warmstart[:] = 0.0
        self._set_gains("f160")
        self.getup_hold_ok = 0.0; self.getup_hold_t = 0.0
        if self.v12 is not None:
            try:
                self.v12.close()
            except Exception:
                pass
            self.v12 = None
        self.last_getup = {}
        try:
            mujoco.mj_forward(self.sim.model, self.sim.data)
        except Exception:
            pass

    def _step_getup(self):
        """V12 RL getup tick.  V12 runs its own 800 Hz local loop on the FSM world; we mirror qpos/qvel into the
        FSM sim for display/telemetry.  Success/fault come from the V12 protocol (stable 50x40 ms / s[0] guards)."""
        if self.v12 is None:
            self._enter_passive("V12 unavailable")
            return
        info = self.v12.tick()
        self.sim.data.qpos[:] = info["qpos"]
        self.sim.data.qvel[:] = info["qvel"]
        try:
            mujoco.mj_forward(self.sim.model, self.sim.data)
        except Exception:
            pass
        self.getup_metrics = dict(info["metrics"])
        self.last_getup = dict(phase=info["phase"], phase_name=info["phase_name"], kp=0.0, kd=0.0, retry=info["retry"])
        if info["success"]:
            print("[getup] V12 HOLD stable 2.0 s (up=%.3f phase=%s elapsed=%.2fs retry=%d) -> FACTORY_STAND" % (
                self._upright(), info["phase_name"], info["elapsed"], info["retry"]), flush=True)
            self._enter_stand("v12 HOLD stable")
            return
        if info["fault"]:
            print("[getup] V12 stop fault=%s (elapsed=%.2fs phase=%s retry=%d) -> PASSIVE; press R/lane reset; u retry" % (
                info["fault"], info["elapsed"], info["phase_name"], info["retry"]), flush=True)
            self._enter_passive("V12 stop: %s" % info["fault"])

    def _set_wheel_limit(self, model=None):
        """Per-model wheel target limit (training-contract aligned):
        * w3l_7000 (r07 w3N_7000), r09a_500 (r09A w3Q_500), him_p9500_dag2 (HIM-P9500-D01), him_p9500_d04 (HIM-P9500-D04 student_032), him_p9500_d05 (HIM-P9500-D05 student_048) and him_d04_pp5 (HIM-D04-032-PP5, same three HIM342 models): NO-CLAMP (ctrllimited=False, ctrlrange +-1000 == max |10*clip(a,+-100)|);
        * w3l_2000/3500/4000 (r05 +-12) and all legacy models/F160: wheel target clamp +-12 rad/s (ctrllimited=True).
        """
        model = self.model if model is None else str(model)
        ids = [self.sim.aid[n] for n in H.WHEELS]
        if model in ("w3l_7000", "r09a_500", "him_p9500_dag2", "him_p9500_d04", "him_p9500_d05", "him_d04_pp5"):
            self.sim.model.actuator_ctrllimited[ids] = False
            self.sim.model.actuator_ctrlrange[ids] = [-WHEEL_CTRL_NOCLAMP, WHEEL_CTRL_NOCLAMP]
        else:
            self.sim.model.actuator_ctrllimited[ids] = True
            self.sim.model.actuator_ctrlrange[ids] = [-WHEEL_CTRL_LIMIT, WHEEL_CTRL_LIMIT]

    def _enter_walk(self, model, why="key", allow_stand=False):
        mm = str(model).lower()
        model = _norm_model(mm)
        if self.state in ("FLATWALK", "F160WALK"):
            if model == self.model:
                return True
        elif self.state == "FACTORY_STAND" and (allow_stand or self.resume_after_getup):
            pass   # post-getup weight re-attach (only after auto getup; normal STAND still requires R/READY)
        elif self.state not in ("READY", "GETUP"):
            if self.t - self._last_hint > 1.0:
                self._last_hint = self.t
                print("[model] start needs READY: press R or a lane key first (state=%s)" % self.state, flush=True)
            return False
        if self.state == "GETUP":
            self._leave_getup()
        from_stand = (self.state == "FACTORY_STAND")
        was_armed = bool(self.resume_after_getup)
        saved = self.resume_model
        self.resume_after_getup = False
        self.resume_ready_ticks = 0
        self.getup_auto = False
        self.model = model
        self._set_wheel_limit(model)
        self.settle_left = 0
        if model == "v454":
            self._set_gains("v454")
            self.v454.reset()
            self.state = "FLATWALK"
            print("[model] -> v454 合一模型 (K1012 m120 diagnostic) FLATWALK (%s)  [平地/转向/倒车/横移/零杆保持=v449不变; 上楼梯=K1012 native b8258567…; 342+mem4; wheel kd1 diagnostic; 满W→vx%.2f%s]" % (
                why, self.fwd_max, "（平地不限速；上梯 z 慢速×0.5 或 --fwd-max 0.8）" if self.fwd_max >= 1.0 else ""), flush=True)
        elif model == "v454_old":
            self._set_gains("v454")
            self.v454_old.reset()
            self.state = "FLATWALK"
            print("[model] -> 旧 v454r2 (up=v453 F160) FLATWALK (%s)  [fallback/A-B; flat/down=v449; 342+mem4; wheel kd1; 满W→vx%.2f%s]" % (
                why, self.fwd_max, "（平地不限速；上梯 z 慢速×0.5 或 --fwd-max 0.8）" if self.fwd_max >= 1.0 else ""), flush=True)
        elif model == "v449":
            self._set_gains("v449")
            self.v449.reset()
            self.state = "FLATWALK"
            print("[model] -> v449 旧合一模型 FLATWALK (%s)  [legacy 对照: 342+mem4; wheel kd1; 满W→vx1.2; 含旧石阶]" % why, flush=True)
        elif model == "soup75":
            self._set_gains("f160")      # W2 plant: legs kp55/kd2, wheels kp0/kd2
            self.w2.reset()
            self.settle_left = 0         # W2.1 eval stairs: settle=0
            self.state = "F160WALK"      # direct-walk state (model=soup75 in telemetry)
            print("[model] -> W2.1 soup75 全地形合一 (W2 合同: 342/16; cmd×[2,2,.25]; leg .25; wheel 10; alpha 1.0; 无 cap/soft; legs 55/2 wheels kd2; settle=0; 满W→vx%.2f; z 慢速×0.5→%.2f; wz 直通) [%s]" % (
                self.w2_fwd_max, self.w2_fwd_max * SLOW_SCALE, why), flush=True)
        elif model == "ctrl_200":
            self._set_gains("f160")      # W2 plant: legs kp55/kd2, wheels kp0/kd2
            self.ctrl200.reset()
            self.settle_left = 0         # W2 protocol: settle=0
            self.state = "F160WALK"      # direct-walk state (model=ctrl_200 in telemetry)
            print("[model] -> W2.5 S1 ctrl_200 全地形合一 (W2 合同: 342/16; cmd×[2,2,.25]; leg .25; wheel 10; alpha 1.0; 无 cap/soft; legs 55/2 wheels kd2; settle=0; 满W→vx%.2f; z 慢速×0.5→%.2f; wz 直通) [W2.5 S1 对照臂 stage-200 SHA 6526562a…; SIM_ONLY 研究权重, 未过研究筛选门/非候选, 不可上真机] [%s]" % (
                self.w2_fwd_max, self.w2_fwd_max * SLOW_SCALE, why), flush=True)
        elif model == "c2_50":
            self._set_gains("f160")      # W2 plant: legs kp55/kd2, wheels kp0/kd2
            self.c2.reset()
            self.settle_left = 0         # W2 protocol: settle=0
            self.state = "F160WALK"      # direct-walk state (model=c2_50 in telemetry)
            print("[model] -> W2.4 C2_50 全地形合一 (W2 合同: 342/16; cmd×[2,2,.25]; leg .25; wheel 10; alpha 1.0; 无 cap/soft; legs 55/2 wheels kd2; settle=0; 满W→vx%.2f; z 慢速×0.5→%.2f; wz 直通) [W2.4 C2_50 SHA bac33a72…; SIM_ONLY 研究权重, 左前膝/完整运动验收未过, 不可上真机] [%s]" % (
                self.w2_fwd_max, self.w2_fwd_max * SLOW_SCALE, why), flush=True)
        elif model in HIM_MODELS:
            self._set_gains("f160")      # HIM 342/16 contract: legs kp55/kd2, wheels kp0/kd2
            {"him_p9500_dag2": self.p9500, "him_p9500_d04": self.d04, "him_p9500_d05": self.d05}[model].reset()
            self.settle_left = 0
            self.state = "F160WALK"
            if model == "him_p9500_d05":
                _lab = "HIM-P9500-D05 r01 joint01 student_048 (round48 中间点; 非最终 student_064)"
                _sha = "66fcab56…"
                _extra = "D05 r01 下坡转向课程长训（D04 配方+下坡转向脉冲；父点 D03 ppo_0100 efef337a…/019d7961…；r01 已完成 64 轮 END 19:08，本权重=round48；critic 陈旧未拟合；HOLD/SIM_ONLY 非候选）"
            elif model == "him_p9500_d04":
                _lab = "HIM-P9500-D04 student_032 (原始 round32; 非 avg)"
                _sha = "0a7eb835…"
                _extra = "联合蒸馏 D04 joint01：P9500 教楼梯、D03 教坡/恢复、fsall16 教平地高姿态；critic 陈旧未拟合；HOLD/SIM_ONLY"
            else:
                _lab = "HIM-P9500-D01-dag2"
                _sha = "a3d905fe…"
                _extra = "P1_500 HIMLoco + P9500 教师快速蒸馏"
            print("[model] -> %s (%s; 342/16; 内嵌命令盲 HIM 估计器+actor+Head24; q-q0 轮槽0; 实测 dq*.05; leg .25; wheel 10; alpha 1.0; 无 cap/soft; legs 55/2 wheels kd2; settle=0; 满W→vx%.2f; z慢速×0.5→%.2f; vy±%.2f; wz±%.2f; NO-CLAMP 轮目标±1000 (ctrllimited=False); 无航向/步态时钟; 教师仅训练用、推理不加载; 研究非候选/不可真机) [SHA %s]" % (
                _lab, _extra, self.him_fwd_max, self.him_fwd_max * SLOW_SCALE, HIM_VY_MAX, HIM_WZ_MAX, _sha), flush=True)
        elif model == "him_d04_pp5":
            self._set_gains("f160")      # HIM342 contract: legs kp55/kd2, wheels kp0/kd2
            self.pp5.reset()             # resets shared high observer (d04) + d03/d01 helpers + Transition state
            self.settle_left = 0
            self.state = "F160WALK"
            print("[model] -> HIM-D04-032-PP5 (PP5 稳定优先高度过渡 composite; high=D04 s032 0a7eb835… + stable=D01 dag2 a3d905fe… + slow=D03 ppo_0100 019d7961…; 三模型共享同一342历史(high observer)，实际融合动作回填 last_action; pp5.py SHA 19d95955… 原样; HIM342 合同同 D04: leg .25/wheel 10/alpha1.0/无 cap/soft; legs 55/2 wheels kd2; 满W→vx%.2f; z×0.5→%.2f; vy±%.2f; wz±%.2f; NO-CLAMP 轮±1000; 无航向/步态时钟/地图/接触真值/未来指令后处理; 仅 local IMU/关节/操作者命令; 研究非候选/不可真机; HOLD/SIM_ONLY) [PP5 zip f743b754…]" % (
                self.him_fwd_max, self.him_fwd_max * SLOW_SCALE, HIM_VY_MAX, HIM_WZ_MAX), flush=True)
        elif model in ("w3l_2000", "w3l_3500", "w3l_4000", "w3l_7000", "r09a_500"):
            self._set_gains("f160")      # W2/W3 plant: legs kp55/kd2, wheels kp0/kd2
            {"w3l_2000": self.w3_2000, "w3l_3500": self.w3_3500, "w3l_4000": self.w3_4000, "w3l_7000": self.w3_7000, "r09a_500": self.a500}[model].reset()
            self.settle_left = 0
            self.state = "F160WALK"
            _w3meta = {
                "w3l_2000": ("2a3d1023…", "W3L_2000 均衡首选", "轮目标±12 rad/s"),
                "w3l_3500": ("bc5edeed…", "W3L_3500 A108/B/探针最强备选", "轮目标±12 rad/s"),
                "w3l_4000": ("fa9a9491…", "W3L_4000 r05 部署候选(旧门 strict7/gait11/long23；四腿0/10；SIM_ONLY 非最终)", "轮目标±12 rad/s"),
                "w3l_7000": ("e0a94a81…", "W3N_7000 r07 低速楼梯专项(研究, 非候选; A108/B 108/108, flat177, slope171; 旧门未过 strict6/gait6; 下台阶8/12/16全摔; 四腿0/10)", "NO-CLAMP 轮目标±1000 (ctrllimited=False)"),
                "r09a_500": ("ae525a6f…", "A500 (r09A w3Q_500) 恢复 Stage A(研究, 非候选; A108/B 108/108, flat179, stairs12, slope173/2/47; 旧门未过 strict6/gait7; four_leg1/10; down_08 24/24摔; Stage B 门禁未过)", "NO-CLAMP 轮目标±1000 (ctrllimited=False)"),
            }[model]
            print("[model] -> W3.2 %s 全地形合一 (W2 合同: 342/16; cmd×[2,2,.25]; leg .25; wheel 10; alpha 1.0; no cap/soft; legs 55/2 wheels kd2; settle=0; 满W→vx%.2f; z 慢速×0.5→%.2f; wz 直通; 训练包线 flat vx±0.70/vy±0.40/wz±0.90; %s) [SHA %s; %s; checkpoint-only SIM_ONLY, 非最终验收, 不可真机]" % (
                model, self.w3_fwd_max, self.w3_fwd_max * SLOW_SCALE, _w3meta[2], _w3meta[0], _w3meta[1]), flush=True)
        else:
            self._set_gains("f160")
            self.f160.reset()
            self.settle_left = SETTLE_TICKS
            self.state = "F160WALK"
            print("[model] -> F160 直连合一模型 F160WALK (%s)  [上楼/直行; 342/16; settle=%d; 满W vx=%.2f; 仅前进，wz=0]" % (
                why, SETTLE_TICKS, self.f160_fwd_max), flush=True)
        if from_stand:
            print("[getup] weight re-attached after auto getup: -> %s (%s; pilot history/EMA reset; no lane reset; stick=(%+.2f,%+.2f,%+.2f); FSM %s)" % (
                model, "saved weight" if (was_armed and saved == model) else "operator-selected weight",
                float(self.stick[0]), float(self.stick[1]), float(self.stick[2]), self.state), flush=True)
        return True

    def _enter_stand(self, why="key"):
        if self.state in ("FACTORY_STAND", "READY") and why != "READY upright":
            return
        if self.state == "GETUP":
            self._leave_getup()
        if self.state == "PASSIVE":
            print("[model] passive: press u (or 8/O) for V12 GETUP, or R/lane to reset to READY", flush=True)
            return
        self.state = "FACTORY_STAND"
        self.settle_left = 0
        self._set_gains("stand")
        if why in ("S8 HOLD stable", "v12 HOLD stable") and self.getup_auto and self.resume_model:
            # Auto getup after a walking fall: arm weight re-attach (walk resumes after FS settle; weight/pilot reset).
            self.resume_after_getup = True
            self.resume_ready_ticks = 0
            print("[getup] auto weight re-attach armed: %s (FACTORY_STAND settle: non-F160 auto resume after %d ticks; F160 waits for forward stick; keys j/k/2/b/m/n/v switch weight & resume; 0 cancels)"
                  % (self.resume_model, POST_GETUP_RESUME_TICKS), flush=True)
        else:
            self.resume_after_getup = False
            self.resume_ready_ticks = 0
        print("[model] -> FACTORY_STAND (%s)  [hold DEFAULT_POS kp%.0f/kd%.0f]" % (why, self.stand_kp, self.stand_kd), flush=True)

    def _enter_passive(self, why="key"):
        self.pending_fall=None
        self.manual_pending=False
        if self.state == "PASSIVE":
            return
        if self.state == "GETUP":
            self._leave_getup()
        if self.state in ("F160WALK", "FLATWALK"):
            self.resume_model = self.model       # weight that was walking when the fall happened
        elif self.state == "FACTORY_STAND":
            self.resume_model = None             # fell while standing: no walking weight to re-attach
        self.resume_after_getup = False
        self.resume_ready_ticks = 0
        self.getup_auto = False
        if self.state in ("F160WALK", "FLATWALK"):
            self.falls += 1
        self.state = "PASSIVE"
        self.settle_left = 0
        print("[model] -> PASSIVE (%s)  [zero-torque damping; R/lane=reset, 8=stand]" % why, flush=True)

    def request(self, name):
        if name is None:
            return self.state
        n = str(name).strip()
        u = n.upper()
        if u in ("RESET", "R"):
            self.reset_lane(self.lane)
        elif n.startswith("LANE:"):
            self.reset_lane(n.split(":", 1)[1])
        elif n in LANES:
            self.reset_lane(n)
        elif u in ("F160", "F160WALK", "V"):
            self._enter_walk("f160", "request")
        elif u in ("FLATWALK",):
            # FLATWALK = current flat-walk model (default w3L_2000; also v454 / v454_old / v449 / c2_50 / soup75 / w3L_3500)
            self._enter_walk(self.model if self.model in ("v454", "v454_old", "v449", "ctrl_200", "c2_50", "soup75", "w3l_2000", "w3l_3500", "w3l_4000", "w3l_7000", "r09a_500", "him_p9500_dag2", "him_p9500_d04", "him_p9500_d05", "him_d04_pp5") else "w3l_2000", "request")
        elif u in ("V454", "V454WALK", "2"):
            self._enter_walk("v454", "request")
        elif u in ("V454OLD", "V454_OLD", "V454R2_OLD"):
            self._enter_walk("v454_old", "request")
        elif u in ("SOUP75", "SOUP75WALK", "W2SOUP75"):
            self._enter_walk("soup75", "request")
        elif u in ("GETUP", "S8GETUP", "S8", "U"):
            self._enter_getup("request")
        elif u in ("C2_50", "C2_50WALK", "C2", "W2C2", "W2C2_50", "W2C2_50WALK", "M"):
            self._enter_walk("c2_50", "request")
        elif u in ("CTRL_200", "CTRL_200WALK", "CTRL200", "S1CTRL", "S1CTRL_200", "W2", "W2WALK", "W2CTRL", "W2CTRL_200", "B"):
            self._enter_walk("ctrl_200", "request")
        elif u in ("V449", "V449WALK"):
            self._enter_walk("v449", "request")
        elif u in ("FACTORY_STAND", "STAND", "FS", "8"):
            self._enter_stand("request")
        elif u in ("W3L_2000", "W3_2000", "W3L2000", "W3", "W3L", "J"):
            self._enter_walk("w3l_2000", "request")
        elif u in ("W3L_3500", "W3_3500", "W3L3500", "K"):
            self._enter_walk("w3l_3500", "request")
        elif u in ("W3L_4000", "W3_4000", "W3L4000", "L"):
            self._enter_walk("w3l_4000", "request")
        elif u in ("W3L_7000", "W3N_7000", "W3N7000", "W3_7000", "I"):
            self._enter_walk("w3l_7000", "request")
        elif u in ("R09A_500", "A500", "W3Q_500", "W3Q500", "R09_500", "P"):
            self._enter_walk("r09a_500", "request")
        elif u in ("HIM_P9500_DAG2", "HIM_P9500", "HIM9500", "P9500", "DAG2", "D01", "H"):
            self._enter_walk("him_p9500_dag2", "request")
        elif u in ("HIM_P9500_D04", "HIM_D04", "D04", "STUDENT_032", "STUDENT032", "Y"):
            self._enter_walk("him_p9500_d04", "request")
        elif u in ("HIM_D04_032_PP5", "HIM_D04_PP5", "PP5", "D04_PP5", "T"):
            self._enter_walk("him_d04_pp5", "request")
        elif u in ("HIM_P9500_D05", "HIM_D05", "D05", "STUDENT_048", "STUDENT048", "X"):
            self._enter_walk("him_p9500_d05", "request")
        elif u in ("PASSIVE", "0"):
            self._enter_passive("request")
        else:
            print("[key] unknown request %r" % name, flush=True)
        return self.state

    def cycle_lane(self, step):
        """Gamepad lane cycling: reset to the prev/next preset lane (explicit user selection)."""
        order = list(LANES)
        i = order.index(self.lane) if self.lane in order else 0
        self.reset_lane(order[(i + step) % len(order)])
        return self.lane

    def handle_pad_action(self, act):
        """Gamepad button action -> same semantics as keyboard.  There is NO R3 binding;
        triangle (0x133, Xbox Y) switches to F160, square (0x134, Xbox X) switches to v449."""
        if not act:
            return False
        if act in ("v454", "v449"):
            if not (self.state == "FLATWALK" and self.model == act):
                self._enter_walk(act, "pad square" if act == "v454" else "pad legacy")
        elif act == "f160":
            if self.state == "F160WALK":
                self._enter_stand("pad R3 F160")
            else:
                self._enter_walk("f160", "pad R3 F160")
        elif act == "getup":
            if self.state in ("PASSIVE", "READY", "FACTORY_STAND"):
                self._enter_getup("pad triangle")
        elif act == "w3_toggle":
            # gamepad D-pad up: cycle W3 weights 2000 -> 3500 -> 4000 -> 2000; from any other model -> w3L_2000 (default W3)
            nxt = W3_WEIGHT_CYCLE[(W3_WEIGHT_CYCLE.index(self.model) + 1) % len(W3_WEIGHT_CYCLE)] if self.model in W3_WEIGHT_CYCLE else "w3l_2000"
            if not (self.state == "F160WALK" and self.model == nxt):
                self._enter_walk(nxt, "pad D-pad up w3_cycle")
        elif act == "stand":
            self._enter_stand("pad circle")
        elif act == "stop":
            self.stick[:] = 0.0
        elif act == "passive":
            self._enter_passive("pad Select")
        elif act == "reset":
            self.reset_lane(self.lane)
        elif act == "spawn":
            self.reset_lane("spawn")
        elif act == "lane_prev":
            self.cycle_lane(-1)
        elif act == "lane_next":
            self.cycle_lane(+1)
        else:
            return False
        return True

    def handle_key(self, ch):
        if not ch:
            return False
        if ch == "w":
            self.stick[0] = 1.2
        elif ch == "s":
            self.stick[0] = -0.8
        elif ch == "a":
            self.stick[1] = 0.4
        elif ch == "d":
            self.stick[1] = -0.4
        elif ch == "q":
            self.stick[2] = 0.8
        elif ch == "e":
            self.stick[2] = -0.8
        elif ch == " ":
            self.stick[:] = 0.0
        elif ch in ("v", "V"):
            if self.state == "F160WALK":
                self._enter_stand("key v")
            else:
                self._enter_walk("f160", "key v")
        elif ch in ("b", "B"):
            if not (self.state == "F160WALK" and self.model == "ctrl_200"):
                self._enter_walk("ctrl_200", "key b")
        elif ch in ("m", "M"):
            if not (self.state == "F160WALK" and self.model == "c2_50"):
                self._enter_walk("c2_50", "key m")
        elif ch in ("n", "N"):
            if not (self.state == "F160WALK" and self.model == "soup75"):
                self._enter_walk("soup75", "key n")
        elif ch in ("j", "J"):
            if not (self.state == "F160WALK" and self.model == "w3l_2000"):
                self._enter_walk("w3l_2000", "key j")
        elif ch in ("k", "K"):
            if not (self.state == "F160WALK" and self.model == "w3l_3500"):
                self._enter_walk("w3l_3500", "key k")
        elif ch in ("l", "L"):
            if not (self.state == "F160WALK" and self.model == "w3l_4000"):
                self._enter_walk("w3l_4000", "key l")
        elif ch in ("i", "I"):
            if not (self.state == "F160WALK" and self.model == "w3l_7000"):
                self._enter_walk("w3l_7000", "key i")
        elif ch in ("p", "P"):
            if not (self.state == "F160WALK" and self.model == "r09a_500"):
                self._enter_walk("r09a_500", "key p")
        elif ch in ("h", "H"):
            if not (self.state == "F160WALK" and self.model == "him_p9500_dag2"):
                self._enter_walk("him_p9500_dag2", "key h")
        elif ch in ("y", "Y"):
            if not (self.state == "F160WALK" and self.model == "him_p9500_d04"):
                self._enter_walk("him_p9500_d04", "key y")
        elif ch in ("t", "T"):
            if not (self.state == "F160WALK" and self.model == "him_d04_pp5"):
                self._enter_walk("him_d04_pp5", "key t")
        elif ch in ("x", "X"):
            if not (self.state == "F160WALK" and self.model == "him_p9500_d05"):
                self._enter_walk("him_p9500_d05", "key x")
        elif ch == "z":
            self.slow = not self.slow
            print("[slow] %s  [v454/v454_old/v449 stick ×%.1f -> full W vx %.2f；上梯用；F160 直连不受影响；键盘 z 切换 / 手柄按住 L2 ×0.4]" % (
                "ON" if self.slow else "OFF", SLOW_SCALE, self.fwd_max * SLOW_SCALE), flush=True)
        elif ch == "2":
            if not (self.state == "FLATWALK" and self.model == "v454"):
                self._enter_walk("v454", "key 2")
        elif ch in ("u", "U"):
            self._enter_getup("key u")
        elif ch in ("8", "o", "O"):
            if self.state == "PASSIVE":
                self._enter_getup("key 8/O from PASSIVE")
            else:
                self._enter_stand("key 8/O")
        elif ch == "0":
            self._enter_passive("key 0")
        elif ch in ("r", "R"):
            self.reset_lane(self.lane)
        elif ch in LANE_KEYS:
            self.reset_lane(LANE_KEYS[ch])
        else:
            return False
        return True

    # ------------------------------------------------------------ control tick
    def step(self, stick=None):
        """One 20 ms control tick.  Reads keys/stick, body upright, time, and the selected model's obs only."""
        self.t += CTRL_DT
        self.last_cmd = (0.0, 0.0, 0.0)
        if stick is not None:
            self.stick = np.asarray(stick, dtype=float)
        up = self._upright()
        if self.state not in ("PASSIVE", "READY", "GETUP") and up < TILT_PASSIVE:
            self.n_passive_guard += 1
            self._enter_passive("upright<%.2f guard" % TILT_PASSIVE)
            if not self.auto_used:self.pending_fall=0
        if self.state == "READY":
            if self.stick[0] > 0.02:
                self._enter_walk(self.model, "stick W")
            if self.state == "READY":
                return self.telemetry()
        if self.state == "GETUP":
            self._step_getup()
            return self.telemetry()
        if self.state == "FLATWALK":
            eff = self.stick * (SLOW_SCALE if self.slow else 1.0)   # z / --slow (stairs); default flat = unlimited
            if self.model in ("v454", "v454_old"):
                # full W (1.2) -> vx = fwd_max (default 1.2 => unlimited flat, vx~1.0); reverse/strafe/turn keep full range.
                vx = float(eff[0]) * (self.fwd_max / 1.2) if eff[0] > 0.0 else float(eff[0])
                cmd = np.clip(np.array([vx, eff[1], eff[2]]), V449_LIMITS_LO, V449_LIMITS)
                self.last_cmd = (float(cmd[0]), float(cmd[1]), float(cmd[2]))
                (self.v454 if self.model == "v454" else self.v454_old).step(cmd)
            else:
                cmd = np.clip(eff, V449_LIMITS_LO, V449_LIMITS)
                self.last_cmd = (float(cmd[0]), float(cmd[1]), float(cmd[2]))
                self.v449.step(cmd)
        elif self.state == "F160WALK":
            if self.model in ("soup75", "c2_50", "ctrl_200", "w3l_2000", "w3l_3500", "w3l_4000", "w3l_7000", "r09a_500", "him_p9500_dag2", "him_p9500_d04", "him_p9500_d05", "him_d04_pp5"):
                eff = self.stick * (SLOW_SCALE if self.slow else 1.0)
                if self.model in HIM_MODELS or self.model == "him_d04_pp5":
                    # HIMLoco command envelope (flat 27 endpoints): vx +-0.80, vy +-0.40, wz +-1.00; z slow x0.5 -> vx 0.40
                    vx = float(np.clip(eff[0], -0.8, 1.2))
                    vx = vx * (self.him_fwd_max / 1.2) if vx >= 0.0 else vx * (HIM_REV_MAX / 0.8)
                    vy = float(np.clip(eff[1], -0.4, 0.4)) * (HIM_VY_MAX / 0.4)
                    wz = float(np.clip(eff[2], -0.8, 0.8)) * (HIM_WZ_MAX / 0.8)
                elif self.model in ("w3l_2000", "w3l_3500", "w3l_4000", "w3l_7000", "r09a_500"):
                    # W3.2-long trained flat envelope: vx ±0.70 (full W -> +0.70, full S -> -0.70), vy ±0.40, wz ±0.90
                    vx = float(np.clip(eff[0], -0.8, 1.2))
                    vx = vx * (self.w3_fwd_max / 1.2) if vx >= 0.0 else vx * (W3_REV_MAX / 0.8)
                    vy = float(np.clip(eff[1], -0.4, 0.4)) * (W3_VY_MAX / 0.4)
                    wz = float(np.clip(eff[2], -0.8, 0.8)) * (W3_WZ_MAX / 0.8)
                else:
                    vx = float(np.clip(eff[0], -0.8, 1.2)) * (self.w2_fwd_max / 1.2)   # soup75 supports reverse too (W2.1 flat reverse 6/6)
                    vy = float(np.clip(eff[1], -0.4, 0.4))
                    wz = float(np.clip(eff[2], -0.8, 0.8))       # explicit steering (flat turn) -> raw wz
                cmd = (vx, vy, wz)
            elif self.settle_left > 0:
                cmd = (0.0, 0.0, 0.0)
                self.settle_left -= 1
            else:
                vx = float(np.clip(self.stick[0], 0.0, 1.2)) * (self.f160_fwd_max / 1.2)
                wz = 0.0
                cmd = (vx, 0.0, wz)
            self.last_cmd = (float(cmd[0]), float(cmd[1]), float(cmd[2]))
            if self.model in ("soup75", "c2_50", "ctrl_200", "w3l_2000", "w3l_3500", "w3l_4000", "w3l_7000", "r09a_500"):
                if self.model == "soup75":
                    pilot = self.w2
                elif self.model == "c2_50":
                    pilot = self.c2
                elif self.model == "ctrl_200":
                    pilot = self.ctrl200
                elif self.model == "w3l_2000":
                    pilot = self.w3_2000
                elif self.model == "w3l_3500":
                    pilot = self.w3_3500
                elif self.model == "w3l_4000":
                    pilot = self.w3_4000
                elif self.model == "w3l_7000":
                    pilot = self.w3_7000
                else:
                    pilot = self.a500
                pilot.step(cmd)
            elif self.model in HIM_MODELS:
                {"him_p9500_dag2": self.p9500, "him_p9500_d04": self.d04, "him_p9500_d05": self.d05}[self.model].step(cmd)
            elif self.model == "him_d04_pp5":
                self.pp5.step(cmd)
            else:
                self.f160.step(cmd)
        elif self.state == "PASSIVE":
            self._apply_passive()
            if self.pending_fall is not None:
                self.pending_fall+=1
                if self.pending_fall>200:
                    self.pending_fall=None
                    print("[getup] settle timeout; staying PASSIVE")
                elif self.pending_fall>=60:
                    dq=self.sim.get_dq()
                    if max(abs(dq[:12]))<1.7 and max(abs(dq[12:]))<4 and np.linalg.norm(self.sim.parts()[0])<1:
                        self.auto_used=True
                        self._enter_getup("guard settled")
        else:
            self._apply_stand()
            if self.state == "FACTORY_STAND" and self.resume_after_getup:
                self.resume_ready_ticks += 1
                target_model = self.resume_model if self.resume_model in ("f160", "v454", "v454_old", "v449", "ctrl_200", "c2_50", "soup75", "w3l_2000", "w3l_3500", "w3l_4000", "w3l_7000", "r09a_500", "him_p9500_dag2", "him_p9500_d04", "him_p9500_d05", "him_d04_pp5") else self.model
                if target_model == "f160":
                    # F160 zero command creeps forward (~0.47 m/s): do NOT auto-enter on zero stick; wait for forward command.
                    wake = float(self.stick[0]) > 0.02
                else:
                    # W3/W2/v454/v449 zero command is safe to hold (measured drift <5 mm/2 s): auto resume after 15 ticks,
                    # or immediately when the operator is already pushing a stick (same stick response as before the fall).
                    wake = (float(np.max(np.abs(self.stick))) > 0.05) or (self.resume_ready_ticks >= POST_GETUP_RESUME_TICKS)
                if wake:
                    self._enter_walk(target_model, "post-getup resume")
        return self.telemetry()

    def telemetry(self):
        """Logging/UI only (never used for control decisions)."""
        p = self.sim.root_xyz()
        vb = self.sim.vel_body()
        return dict(state=self.state, model=self.model, policy_id=f"{self.model}@{CONTROL_REVISION}", lane=self.lane, t=round(self.t, 3),
                    x=round(float(p[0]), 4), y=round(float(p[1]), 4), z=round(float(p[2]), 4),
                    yaw=round(self._yaw(), 4), upright=round(self._upright(), 4), tilt=round(float(self.sim.tilt_deg()), 2),
                    vx=round(float(vb[0]), 3), vy=round(float(vb[1]), 3), settle_left=int(self.settle_left),
                    fwd_max=self.fwd_max, f160_fwd_max=self.f160_fwd_max, w2_fwd_max=self.w2_fwd_max, w3_fwd_max=self.w3_fwd_max, slow=bool(self.slow),
                    cmd=[round(float(c), 3) for c in self.last_cmd],
                    getup_phase=(self.last_getup.get("phase_name", "") if self.state == "GETUP" else ""),
                    getup_retry=(int(self.last_getup.get("retry", 0)) if self.state == "GETUP" else 0))


def _parse_script(s):
    out = []
    for part in s.split(","):
        part = part.strip()
        if not part:
            continue
        name, dur = part.split(":")
        out.append((name.strip(), float(dur)))
    return out


def run_script(fsm, script, cmd, lane=None, verbose=True):
    """Headless script: "STATE:secs,..." with stick=cmd while walking (FLATWALK or F160WALK)."""
    if lane is not None:
        fsm.reset_lane(lane)
    rows = []
    for state, dur in _parse_script(script):
        fsm.request(state)
        n = int(round(dur / CTRL_DT))
        ups = []
        for _ in range(n):
            st = np.asarray(cmd, float) if fsm.state in ("FLATWALK", "F160WALK") else np.zeros(3)
            tel = fsm.step(st)
            ups.append(tel["upright"])
        tel = fsm.telemetry()
        tel["up_min"] = round(min(ups), 4) if ups else tel["upright"]
        tel["seg"] = state
        tel["dur"] = dur
        rows.append(tel)
        if verbose:
            print("[smoke] " + json.dumps(tel, ensure_ascii=False), flush=True)
    return rows


def _find_legacy_as2w_dir():
    """Locate old as2w_fsm (as2w_fsm.py + anymotion_fsm.py) for AnyMotion legacy window."""
    here = os.path.dirname(os.path.abspath(__file__))
    cands = [os.environ.get("AS2W_LEGACY_DIR"), os.environ.get("AS2W_FSM_DIR"),
             os.path.abspath(os.path.join(here, "..")), "/home/robot/as2w_fsm",
             os.path.abspath(os.path.join(here, "..", "as2w_fsm")), "/home/robot/as2w_fsm"]
    for c in cands:
        if c and os.path.isfile(os.path.join(c, "as2w_fsm.py")) and os.path.isfile(os.path.join(c, "anymotion_fsm.py")):
            return os.path.abspath(c)
    return None


def _legacy_as2w_dispatch(argv):
    """New-FSM entry → old AS2-W engine for capability that MUST run on the old 1.25 ms torque plant:

      --legacy-as2w      old FSM viewer: v449 / F160 合一模型 + AnyMotion (Y+number+Enter; R2/arrows/L2/R3; 2=v449, v/R3=F160)
      --anymotion-menu   old FSM viewer focused on AnyMotion picker (same old plant)
      --anymotion SEQ    headless AnyMotion sequence, e.g. 100,94,82 (old FSM --anymotion)
      --list-anymotion   list the 104 AnyMotion clips

    AnyMotion release v0.1.0 requires the original AS2-W / FSM 1.25 ms Euler+pyramidal torque plant
    (anymotion_fsm.LiveMotion asserts it); it is NOT runnable on the new FSM's F160-native
    implicitfast/elliptic position-actuator plant.  So the new FSM exposes the old AS2-W engine as a
    legacy mode instead of silently changing physics or faking the results.  Normal unified-FSM mode
    (W3/A500/HIM/F160-native, V12 getup, HUD) is untouched.  Remaining args are forwarded verbatim to
    the old FSM (e.g. --no-gamepad, --headless, --script, --duration).
    """
    flags = ("--legacy-as2w", "--anymotion-menu", "--anymotion", "--list-anymotion")
    if not any((a == f) or a.startswith(f + "=") for a in argv for f in flags):
        return False
    out = []; mode = "legacy-viewer"; i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--legacy-as2w":
            mode = "legacy-viewer"
        elif a == "--anymotion-menu":
            mode = "anymotion-viewer"
        elif a == "--list-anymotion":
            mode = "list"; out.append(a)
        elif a == "--anymotion":
            if i + 1 >= len(argv):
                print("[legacy] --anymotion 需要动作序列，例如 --anymotion 100,94,82", flush=True)
                raise SystemExit(2)
            out += [a, argv[i + 1]]; i += 1; mode = "anymotion-headless"
        elif a.startswith("--anymotion="):
            out.append(a); mode = "anymotion-headless"
        else:
            out.append(a)
        i += 1
    old = _find_legacy_as2w_dir()
    if old is None:
        print("[legacy] 找不到老 AS2-W as2w_fsm（需 as2w_fsm.py + anymotion_fsm.py + assets/anymotion）；请设 AS2W_LEGACY_DIR=/path/to/as2w_fsm", flush=True)
        raise SystemExit(2)
    desc = {
        "legacy-viewer": "old FSM viewer：合一模型 v449/F160 + AnyMotion (Y+编号+Enter / 手柄 R2+方向+L2 或 R3)",
        "anymotion-viewer": "AnyMotion viewer (Y+编号+Enter / 手柄 R2+方向+L2 或 R3；回站 FACTORY_STAND)",
        "anymotion-headless": "AnyMotion headless sequence (--anymotion)",
        "list": "AnyMotion 104-clip list",
    }[mode]
    if mode in ("legacy-viewer", "anymotion-viewer") and "--unified-pad" not in out:
        out.append("--unified-pad")          # old FSM guest pad: base D-pad/L1/R1 disabled; R2=AnyMotion layer; R3=F160/△=getup
    print("[legacy] new FSM → 老 AS2-W 引擎 %s：%s  [AnyMotion v0.1.0/old-plant 1.25 ms torque; 合一模型 v449/F160 old plant; 统一手柄层: R2=AnyMotion, R3=F160, △=getup; 新 FSM F160-native 正常模式不受影响]" % (old, desc), flush=True)
    runsh = os.path.join(old, "run.sh")
    if os.path.isfile(runsh):
        os.execv("/bin/bash", ["bash", runsh] + out)
    os.execv(sys.executable, [sys.executable, os.path.join(old, "as2w_fsm.py")] + out)
    return True


def main():
    if _legacy_as2w_dispatch(sys.argv[1:]):
        return
    ap = argparse.ArgumentParser(description="AS2-W 合一模型 FSM — F160-native 环境 + 老 FSM 地形（独立版, SIM_ONLY）")
    g_leg = ap.add_argument_group("legacy AS2-W（AnyMotion + 老合一模型 v449/F160；必须老 1.25ms 力矩 plant；剩余参数转发给老 as2w_fsm）")
    g_leg.add_argument("--legacy-as2w", action="store_true", help="老 AS2-W 引擎窗口：v449/F160 合一模型 + AnyMotion 菜单（2=v449 / v=F160 / R3=F160 / Y+编号+Enter；R2+方向选动作、L2/R3 确认）")
    g_leg.add_argument("--anymotion-menu", action="store_true", help="老 AS2-W 引擎 AnyMotion 窗口（Y+编号+Enter / 手柄 R2+方向+L2 或 R3；回站 FACTORY_STAND）")
    g_leg.add_argument("--anymotion", default=None, metavar="SEQ", help="老 AS2-W 引擎无窗口 AnyMotion 序列，例如 100,94,82")
    g_leg.add_argument("--list-anymotion", action="store_true", help="列出 AnyMotion 104 个动作编号")
    ap.add_argument("--lane", default=DEFAULT_LANE, choices=list(LANES))
    ap.add_argument("--model", default=DEFAULT_MODEL, choices=["v454", "v454_old", "f160", "v449", "ctrl_200", "c2_50", "soup75", "w3l_2000", "w3l_3500", "w3l_4000", "w3l_7000", "r09a_500", "him_p9500_dag2", "him_p9500_d04", "him_p9500_d05", "him_d04_pp5"],
                    help="initial/current model started by W from READY: him_p9500_d05 (DEFAULT since 2026-12-28; HIM-P9500-D05 r01 joint01 student_048; HIM342; HOLD/SIM_ONLY) | w3l_2000 (old default 2026-12-25; W3.2-long balanced first-choice candidate, same W2 342/16 direct contract; checkpoint-only SIM_ONLY) | w3l_3500 (W3.2-long A108/B/probe strongest alternate) | w3l_4000 (W3.2-long r05 it4000 deployment candidate; wheel target +-12 rad/s contract) | w3l_7000 (W3.2-r07 w3N it7000 low-speed stair special; NO-CLAMP wheel contract) | r09a_500 (A500: W3.2-r09A w3Q_500 Stage A recovery; NO-CLAMP wheel contract) | him_p9500_dag2 (HIM-P9500-D01-dag2 distilled HIMLoco; 342->16; NO-CLAMP wheel contract) | him_p9500_d04 (HIM-P9500-D04 student_032 raw, round32; 342->16; NO-CLAMP; HOLD/SIM_ONLY) | him_p9500_d05 (HIM-P9500-D05 r01 joint01 student_048 round48; D04+下坡转向课程; NO-CLAMP; HOLD/SIM_ONLY) | him_d04_pp5 (HIM-D04-032-PP5 composite: s032 + D01 dag2 + D03 ppo_0100; exact pp5.py transition; shared history; NO-CLAMP; HOLD/SIM_ONLY) | ctrl_200 (W2.5 S1 control arm stage-200) | c2_50 (W2.4, A/B) | soup75 (W2.1, A/B) | v454 (K1012 m120 diagnostic wrapper; previous default) | v454_old (prev v454r2, up=v453 F160) | f160 (F160 direct v453) | v449 (legacy, full-speed flat + old stones)")
    ap.add_argument("--yaw", type=float, default=None, help="initial yaw offset override (deg); default = lane preset yaw")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--view", default="chase", choices=list(VIEW_MODES),
                    help="GUI camera mode: chase = follow robot heading, robot bottom-center (default); free = old orbit view (mouse)")
    ap.add_argument("--log-csv", default=None, help="GUI per-tick gamepad+sim CSV path (default: auto logs/gui_YYYYmmdd_HHMMSS.csv)")
    ap.add_argument("--no-log", action="store_true", help="disable GUI per-tick CSV log (also disables console full dump)")
    ap.add_argument("--console-log", default="path", choices=["path", "full", "summary", "none"],
                    help="after the MuJoCo window closes, print to terminal: path (default) = COMPLETE save address (absolute CSV path, rows x cols, bytes, summary, stdout/event log path); full = path block + ALL CSV rows x 37 cols; summary = one-line summary only; none = off")
    ap.add_argument("--no-gamepad", action="store_true", help="disable gamepad input (keyboard only)")
    ap.add_argument("--gamepad-dev", default=None, help="evdev device path (default: auto-detect DualSense/generic pad)")
    ap.add_argument("--gamepad-debug", action="store_true", help="print raw evdev events")
    ap.add_argument("--script", default=None, help='e.g. "FLATWALK:4.0,FACTORY_STAND:1.5" or "F160WALK:4.4,FACTORY_STAND:2.6"')
    ap.add_argument("--cmd", default="1.2,0,0", help="stick (vx,vy,wz) during walking segments / headless run")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--fwd-max", type=float, default=FWD_MAX, help="v454 full-W vx. DEFAULT 1.20 = flat NOT speed-limited (v449 range, vx~1.00 m/s). K1012 full W 1.2 on stairs tilt-stops -> for stairs use keyboard z (slow x0.5 -> vx 0.60), gamepad L2 (x0.4 -> 0.48), or --fwd-max 0.80 (verified stop->8 timings) ")
    ap.add_argument("--slow", action="store_true", help="start in slow mode (same as keyboard z: stick x0.5 -> full W vx 0.60; recommended for stairs / headless stair scripts)")
    ap.add_argument("--f160-fwd-max", type=float, default=F160_FWD_MAX, help="F160-direct full-W vx (default 0.45 = contract stair range max)")
    ap.add_argument("--w2-fwd-max", type=float, default=W2_FWD_MAX, help="W2 direct (ctrl_200 / c2_50 / soup75) full-W vx (default 1.20; eval lab/long 6/6 at 1.0/1.2; z slow x0.5 -> 0.60)")
    ap.add_argument("--w3-fwd-max", type=float, default=W3_FWD_MAX, help="W3.2-long direct (w3L_2000 / w3L_3500) full-W vx (default 0.70 = trained flat vxmax; full S -> -0.70; z slow x0.5 -> 0.35)")
    ap.add_argument("--no-heading", action="store_true", help=argparse.SUPPRESS)  # old launchers, always off
    ap.add_argument("--stand-kp", type=float, default=STAND_KP)
    ap.add_argument("--stand-kd", type=float, default=STAND_KD)
    ap.add_argument("--policy-f160", default=str(F160_POLICY))
    ap.add_argument("--policy-v449", default=str(V449_POLICY))
    ap.add_argument("--policy-v454", default=str(V454_POLICY))
    ap.add_argument("--policy-v454-old", default=str(V454_OLD_POLICY))
    ap.add_argument("--policy-w2", default=str(W2_SOUP75_POLICY))
    ap.add_argument("--policy-c2", default=str(W2_C2_50_POLICY))
    ap.add_argument("--policy-ctrl200", default=str(W2_CTRL_200_POLICY))
    ap.add_argument("--policy-w3l-2000", default=str(W3L_2000_POLICY))
    ap.add_argument("--policy-w3l-3500", default=str(W3L_3500_POLICY))
    ap.add_argument("--policy-w3l-4000", default=str(W3L_4000_POLICY))
    ap.add_argument("--policy-w3l-7000", default=str(W3L_7000_POLICY))
    ap.add_argument("--policy-r09a-500", default=str(R09A_500_POLICY))
    ap.add_argument("--policy-him-p9500", default=str(HIM_P9500_POLICY))
    ap.add_argument("--policy-him-d04", default=str(HIM_D04_POLICY))
    ap.add_argument("--policy-him-9500-d04", dest="policy_him_d04", default=str(HIM_D04_POLICY), help=argparse.SUPPRESS)
    ap.add_argument("--policy-him-d05", default=str(HIM_D05_POLICY))
    ap.add_argument("--policy-him-9500-d05", dest="policy_him_d05", default=str(HIM_D05_POLICY), help=argparse.SUPPRESS)
    ap.add_argument("--policy-him-d03", default=str(HIM_D03_POLICY), help="D03 long01 ppo_0100 ONNX (PP5 slow expert only; SHA 019d7961…)")
    ap.add_argument("--him-fwd-max", type=float, default=HIM_FWD_MAX, help="HIM-P9500 D01/D04 full-W vx (default 0.80 = HIMLoco command endpoint; z slow x0.5 -> 0.40; reverse -0.80; vy +-0.40; wz +-1.00)")
    ap.add_argument("--world", default=str(WORLD_XML))
    ap.add_argument("--list-lanes", action="store_true")
    args = ap.parse_args()
    if args.list_lanes:
        for nm, g in LANES.items():
            t = lane_top(nm)
            extra = ""
            if t:
                if nm == "stones":
                    extra = " top=%.2f y=[%.1f,%.1f]" % (t["top_h"], t["y_min"], t["y_max"])
                else:
                    extra = " top=%.2f plat=[%.2f,%.2f]" % (t["top_h"], t["x_min"], t["ramp_x"])
            print("%-8s start=(%.2f,%.2f) yaw=%+.0f%s" % (nm, g["x0"], g["y0"], g.get("yaw", 0.0), extra))
        return
    build_world()
    fsm = UnifiedFSM(lane=args.lane, model=args.model, fwd_max=args.fwd_max, f160_fwd_max=args.f160_fwd_max,
                     stand_kp=args.stand_kp, stand_kd=args.stand_kd,
                     f160_policy=args.policy_f160, v449_policy=args.policy_v449,
                     v454_policy=args.policy_v454, v454_old_policy=args.policy_v454_old, w2_policy=args.policy_w2,
                     c2_policy=args.policy_c2, ctrl200_policy=args.policy_ctrl200,
                     w3l_2000_policy=args.policy_w3l_2000, w3l_3500_policy=args.policy_w3l_3500, w3l_4000_policy=args.policy_w3l_4000, w3l_7000_policy=args.policy_w3l_7000, r09a_500_policy=args.policy_r09a_500,
                     him_p9500_policy=args.policy_him_p9500, him_d04_policy=args.policy_him_d04, him_d05_policy=args.policy_him_d05, him_d03_policy=args.policy_him_d03, him_fwd_max=args.him_fwd_max,
                     w2_fwd_max=args.w2_fwd_max, w3_fwd_max=args.w3_fwd_max, world_path=args.world)
    if args.yaw is not None:
        fsm.reset_lane(args.lane, yaw_deg=args.yaw)
    if args.slow:
        fsm.slow = True
    print("[unified] 合一模型 FSM · F160-native 环境 + 老 FSM 地形 · 独立版 (SIM_ONLY) | world=%s" % os.path.relpath(str(args.world or WORLD_XML), str(ROOT)), flush=True)
    print("[plant] F160 env: 27.512 kg · 5 ms implicitfast/elliptic/impratio10 · armature .01 · frictionloss .5/.15 · cyl+mesh wheel | 地形=老 FSM(沙泥水/圆锥/障碍/石阶/全部楼梯/斜坡)", flush=True)
    print("[default] --model 默认 = HIM-P9500-D05 r01 joint01 student_048 (D05-048; HIM342; SHA 66fcab56…; HOLD/SIM_ONLY; W 从 READY 用当前模型; j=w3L_2000 k=w3L_3500 l=w3L_4000 i=w3L_7000 p=A500 h=HIM-D01 y=HIM-D04 student_032 x=HIM-D05 student_048 t=PP5 / 手柄 D-pad↑ 循环; 其它 b=ctrl_200 2/□=v454; u/自动=V12 RL 起身; S8 已替换) [D05-048=round48 中间点; D05 r01 最终 student_064 未纳入; 研究非候选, 不可真机验收, 不可真机]", flush=True)
    print("[w3] w3L_2000 (j / --model w3l_2000; 均衡首选; 旧默认): W3.2-long 4096x6000 it2000; SHA 2a3d1023…; flat 179/210, A108 105, B108 103, slope 167/0/41, stairs 12, probe weighted .2350, current critic lane_min .722; 旧门 formal 失败 strict,gait; 四腿 9/10 未达; SIM_ONLY 非最终/不可真机", flush=True)
    print("[w3] w3L_3500 (k / --model w3l_3500; 性能备选): W3.2-long it3500; SHA bc5edeed…; A108 107, B108 106, probe .2254, flat 179, stairs 12; 代价 gait 8 / long 23 / strict 7 / slope 160 / outside 16 / current rough_stones .271; SIM_ONLY 非最终/不可真机", flush=True)
    print("[w3] w3L_4000 (l / --model w3l_4000 / 手柄 D-pad↑ 第3档; 部署候选): W3.2-long r05 it4000; SHA fa9a9491…; flat 179, A108 105, B 99, slope 165, probe 180/480; 旧门 **未过 formal** strict7/gait11/long23; 四腿 0/10; fwd0.8 0/6; 下楼梯 8/12/16 级 24/24 摔; stones value .358; **轮目标±12 rad/s 合同**（FSM 已设 ±12）；SIM_ONLY 非最终/不可真机", flush=True)
    print("[w3] w3L_7000 (i / --model w3l_7000 / 手柄 D-pad↑ 第4档; w3_r07 arm w3N_7000 低速楼梯专项, 研究权重非候选): SHA e0a94a81…; A108 108/108, B 108/108, stairs12, lab/long 24/24, slope 171, flat 177, probe .2084; 旧门 **未过 formal** strict 6/gait 6; 下台阶 8/12/16 级 24/24 摔, fwd0.8 0/6, 四腿 0/10, 左转弱; **NO-CLAMP 轮合同**（ctrllimited=False, ctrlrange±1000；与 2000/3500/4000 的 ±12 不同）；SIM_ONLY 非最终/不可真机", flush=True)
    print("[r09a] A500 (p / --model r09a_500 / 手柄 D-pad↑ 第5档; w3_r09A arm w3Q_500 恢复 Stage A, 研究非候选): SHA ae525a6f…; A108 108/108 (n10 .32 12/12), B 108/108, flat 179, stairs 12, lab/long 24/24, slope fwd173/rev2/iso47; 旧门 **未过 formal** strict 6/gait 7; four_leg 1/10; probe up .2368; down_08/12/16 24/24 摔, down_fwd 0; **Stage B 门禁未过**; **NO-CLAMP 轮合同**（ctrllimited=False, ctrlrange±1000）；SIM_ONLY 非最终/不可真机", flush=True)
    print("[d05] HIM-P9500-D05 r01 joint01 student_048 (x / --model him_p9500_d05 / **默认** / 手柄 D-pad↑ 第8档; D05=在 D04 配方上加下坡转向课程; r01 已完成 64 轮(END 19:08)，此权重=round48 中间点，非最终 student_064; HOLD/SIM_ONLY 研究非候选/不可真机): SHA 66fcab56…; PT 8f971b6e…; runtime b4a9dc36…; policy_id HIM-P9500-D05-joint01-student_048; parent D03 efef337a…/019d7961…; HIM342 合同同 D04（NO-CLAMP 轮±1000; leg .25/wheel 10/alpha1.0; 实测轮 dq; 无 heading/gait/teacher）; 满W→vx .80, z×.5→.40, vy±.40, wz±1.00; P3 audits/STATUS: 高姿态160/160, 早停0/160, 跟踪88/160, 平地综合88/160, 短上95/96, 长上40/48, 短下96/96, 长下48/48, 上坡72/72, 下坡71/72, 推扰40/48, 初倾24/24; round48 summary: push 40/48; critic stale; 未做最终放行; 064 最终点指标未优于 048", flush=True)
    print("[pp5] HIM-D04-032-PP5 (t / --model him_d04_pp5 / 手柄 D-pad↑ 第8档; PP5 稳定优先高度过渡; composite: high=D04 s032 0a7eb835… + stable=D01 dag2 a3d905fe… + slow=D03 019d7961…; exact pp5.py SHA 19d95955…; 三模型共享342历史/实际动作回填; HIM342 合同+NO-CLAMP; 满W→vx .80/z→.40/vy±.40/wz±1.0; 下坡转向×.78+平滑, 抬头×.40, 高姿态恢复/零杆 coast .90/腿.08轮3.5 平滑; 源矩阵 mesh 340/360、GUI 349/360(原版212/209); 跌倒 0/15/5(mesh); 短梯轮速连续越线 78/360、腿目标越界未解决; 上梯仍低/坡上让高/转向变柔; 旧四级111→110/112; 仅离线仿真, HOLD/SIM_ONLY 非候选/不可真机)", flush=True)
    print("[d04] HIM-P9500-D04 student_032 (y / --model him_p9500_d04 / 手柄 D-pad↑ 第7档; 原始 round32 非 avg; 联合蒸馏 D04 joint01; HOLD/SIM_ONLY 研究非候选/不可真机): SHA 0a7eb835…; HIM342 342→16 同 D01 合同（NO-CLAMP 轮±1000; leg .25/wheel 10; 实测轮 dq; 无航向/步态时钟）; 满W→vx 0.80, z×0.5→0.40, vy±0.40, wz±1.00; 核对: 平地高度160/160, 髋160/160, 跟踪88/160, 固定平地早停2, 短楼梯96/96, 长楼梯40/48, 实景48/48, 新起点63/64, 楼梯PD估峰46.23 Nm, 下坡66/72, 推扰32/48; 已知: 高速平地2次早停, 推扰32/48, 过渡姿态门未过, critic陈旧未拟合; **暂不建议真机**, 部署前须 HIM342 合同逐拍对齐, 勿沿用 P9500 控制配置; 长训中 (40轮已完/40+进行中, 最新完整验收32)", flush=True)
    print("[him] HIM-P9500-D01-dag2 (h / --model him_p9500_dag2 / 手柄 D-pad↑ 第6档; HIMLoco P1_500 蒸馏, 研究非候选): SHA a3d905fe…; HIM342 估计器+actor+Head24 342→16; 无航向/步态时钟; 满W→vx 0.80, z×0.5→0.40, vy±0.40, wz±1.00; NO-CLAMP 轮±1000; flat 3/162 早停; 楼 上32/下32; 坡 上7/下24; 0.40 楼61/64, 0.75 楼64/64; 0.40 坡40/48, 0.75 坡44/48; 已知: 0.8 实测≈0.60, wz .9→≈.62, 15/20°上坡未按时, 上楼根高≈.352/下楼≈.311(深蹲), 下楼胫接触峰≈2317N待定位; **SIM_ONLY, 未真机放行**", flush=True)
    print("[models] 2/□ = v454 合一模型 (k1012_m120 deploy 主模型 policy.onnx SHA f4e580e7… = 源 v454r2 同字节; 平地不限速 满W→vx%.2f; 上楼梯=K1012 native b8258567…; 342+mem4; 轮 kd1 diagnostic; 用 z 慢速/L2 上梯) | v/△ = F160 直连 v453 (342/16; wheel kd2; 满W→vx%.2f; settle=%d) | --model v454_old 旧 v454r2(v453 up) | --model v449 legacy" % (args.fwd_max, args.f160_fwd_max, SETTLE_TICKS), flush=True)
    print(f"[control] {fsm.model}@{CONTROL_REVISION} SIM_ONLY | MuJoCo {mujoco.__version__} | no yaw or terrain feedback", flush=True)
    print("[v454] k1012_m120 deploy 包: manifest changed_actions_per_256 flat=0 down=0 up=256; parent=v449 1bda23a2…; up=K1012 native b8258567…; wheel kd1 DIAGNOSTIC (training kd2 -> NOT training-equivalent); 不按 router/memory 自动降速（保留 m120 原始包线 vx[-0.8,+1.2]）", flush=True)
    print("[deploy] 包 deploy_k1012_m120_20261222_DRY_RUN_ONLY: package_status=DRY_RUN_ONLY; source SIM_ONLY; motion_gate=CLOSED; hardware_enabled=false; hardware_runtime_certified=false; hardware_motion_clearance=NOT_CLEARED; sim2sim.status=missing; x86 offline only (CTest 2/2, audit PASS, C++/oracle parity 378 rows/5 scenarios); 未做 CPRO 构建/dry-run/真机，禁止申请运动", flush=True)
    print("[k1012] provider native/train contract: leg kp55/kd2, wheel kp0/kd2.0, leg_action_alpha=0.6, max_wheel_surface_speed=0.65, jam_brake=0, native_wheel_servo=true | m120 (not real-robot cleared; left-front stance-band in-rate 9.5% needs review)", flush=True)
    print("[w2] ctrl_200 (b / --model ctrl_200; 前默认 W2 试测权重): W2.5 S1 对照臂 stage-200; W2 contract cmd×[2,2,.25], leg .25, wheel 10, alpha 1.0, no cap/soft limits, clip100; legs 55/2 wheels kd2; settle=0; wz 直通; SHA 6526562a…; W2.5 eval: flat 6/6 all dirs, lab 6/6 .45–1.2, long 5/6 .45 & 6/6 .6–1.2, wide 6/6, stones 6/6, flightB 1–2/6, flightC 1/6 (check full), stairs10/20 6/6; strict 8/9 (knee_x 未过), gait 11/15, second-sim flat/vy/wz/rough/obst 2/2, stairs/down 0/2; S1 判负: 未达抬幅差/无阶段过研究门, promotable=false/continue_training=false; SIM_ONLY 研究权重, 不可上真机/部署", flush=True)
    print("[w2] c2_50 (m / --model c2_50; A/B): W2.4 C2_50; SHA bac33a72…; flat 6/6 all dirs, lab 6/6, long 5/6 .45 & 6/6 .6+, wide/stones 6/6; strict 8/9 knee_x, gait 11/15; 非候选/SIM_ONLY", flush=True)
    print("[w2] soup75 (n / --model soup75; A/B 保留): W2.1 unified student; 同 W2 合同; SHA 90402542…; W2.1 eval flat 6/6 all dirs + lab/long 6/6 .45–1.2; SIM_ONLY 非候选", flush=True)
    print("[getup] u (或 PASSIVE 时按 8/O，或 guard 摔倒 1.2s 自动) = V12 RL 统一起身 (AS2W_RL_v12_SIM rc2: selected.pt 82->12 + righting phases FOLD/SIDE/RIGHT1-3/RISE/SETTLE/HOLD + control12_fsm 800Hz local loop; 25Hz policy x 32x1.25ms; 20s, retry<=2; replaces S8 fast; SIM_ONLY, 未放行真机)" % (), flush=True)
    print("[keys] 1=spawn 3=flat 4=lab 5=wide 6=long 7=flightB 9=flightC g=stones R=重置当前lane(READY) | W/默认=D05-048 j=w3L_2000 k=w3L_3500 l=w3L_4000 i=w3L_7000 p=A500 h=HIM-D01 y=D04-032 x=D05-048 t=PP5 f=AnyMotion 2/□=v454 v/△=F160 b=ctrl_200 m=c2_50 n=soup75 u=起身(S8) 8/O/○=站定(被动时=起身S8) 0/Select=被动 | W/S/A/D/Q/E stick (v454 满W→vx%.2f 平地不限速; F160只取vx≥0→%.2f; ctrl_200/c2_50/soup75 满W→vx%.2f) space/×=松杆(v454保持/F160不停) | z=慢速×0.5(上梯: vx→%.2f) | c=切换视角" % (args.fwd_max, args.f160_fwd_max, args.w2_fwd_max, args.fwd_max * SLOW_SCALE), flush=True)
    print("[pad] 手柄(自动识别; 统一手柄层 2026-12-28): □=v454 △=getup(V12) R3=F160 ○=站定 ×=松杆 PS=stop L3=视角 Select=被动 Start=重置 | L1/R1 & D-pad←→=上/下一lane D-pad↑=循环权重(w3L_2000→w3L_3500→w3L_4000→w3L_7000→A500→HIM-D01→HIM-D04-032→HIM-D05-048→PP5→w3L_2000) D-pad↓=spawn | L2=精细×0.4(上梯请按住 L2: vx→%.2f) | **R2=AnyMotion 保留层: 新窗口按住=安全锁定(松杆+忽略所有方向/按键；不改 lane/权重)；**R2+R3 或键盘 F → 老 AS2-W AnyMotion 窗口（关闭后自动回新 FSM；run.sh 默认内建）** | 权重切换: 手柄 D-pad↑ / 键盘 j=w3L_2000 k=w3L_3500 l=w3L_4000 i=w3L_7000 p=A500 h=HIM-D01 y=HIM-D04-032 x=HIM-D05-048 t=PP5 / --model w3l_2000|w3l_3500|w3l_4000|w3l_7000|r09a_500|him_p9500_dag2|him_p9500_d04|him_p9500_d05|him_d04_pp5 | --no-gamepad 关闭; --gamepad-dev 指定" % (args.fwd_max * 0.4), flush=True)
    print("[lane] %s start=(%.2f,%.2f) yaw=%+.0f state=%s | READY=冻结reset姿态; 无场景自动逻辑: 无人为键则不切换/不对正/不停顶" % (
        args.lane, LANES[args.lane]["x0"], LANES[args.lane]["y0"], LANES[args.lane].get("yaw", 0.0), fsm.state), flush=True)

    cmd = np.array([float(x) for x in args.cmd.split(",")], float)
    if args.script:
        run_script(fsm, args.script, cmd, lane=None)
        return
    if args.headless:
        for _ in range(int(round(args.seconds / CTRL_DT))):
            st = cmd if fsm.state in ("FLATWALK", "F160WALK") else np.zeros(3)
            fsm.step(st)
        print("[tele] " + json.dumps(fsm.telemetry(), ensure_ascii=False), flush=True)
        return

    # ------------------------------------------------------------ GUI
    while True:
        import mujoco.viewer as viewer
        vstate = {"last_key": [0.0], "stop": threading.Event(), "anymotion_switch": False, "paused": False}
        view = {"mode": args.view if args.view in VIEW_MODES else "chase", "yaw_s": None, "last_toggle": 0.0}

        def toggle_view(now=None):
            now = time.time() if now is None else now
            if now - view["last_toggle"] < 0.25:
                return
            view["last_toggle"] = now
            view["mode"] = "free" if view["mode"] == "chase" else "chase"
            view["yaw_s"] = None
            if view["mode"] == "chase":
                print("[view] -> chase 跟随狗头: 狗头底部中央, 视角方位=狗头yaw (平滑跟随); c/PS 切回自由视角", flush=True)
            else:
                print("[view] -> free 自由视角: 鼠标拖拽/滚轮环绕狗头 (c/PS 切回跟随); 当前 az=%.0f el=%.0f dist=%.2f" % (
                    win.cam.azimuth, win.cam.elevation, win.cam.distance), flush=True)
        gp = None
        if not args.no_gamepad:
            try:
                from gamepad import Gamepad
                gp = Gamepad(dev=args.gamepad_dev, debug=args.gamepad_debug)
                gp.start()
                time.sleep(0.3)
                if gp.connected():
                    print("[pad] connected: %s @ %s | square=v454 triangle=getup R3=F160 L3=camera circle=stand cross=zero PS=stop Select=passive L1/R1=lane D-pad_up=weight cycle(7) D-pad_down=spawn (R2 reserved/safe-lock; AnyMotion legacy only)" % (gp.name, gp.path), flush=True)
                else:
                    print("[pad] no gamepad found (keyboard only; use --gamepad-dev PATH or --no-gamepad)", flush=True)
                    gp = None
            except Exception as ex:
                print("[pad] disabled (%s)" % ex, flush=True)
                gp = None
        pad_suppress = [0.0]

        def key_cb(key):
            try:
                if vstate.get("paused"):
                    return
                ch = chr(key)
                if ch in ("f", "F"):
                    if not vstate["anymotion_switch"]:
                        vstate["anymotion_switch"] = True
                        print("[anymotion] F → 同进程 AnyMotion 模式（老 AS2-W 1.25ms plant；Y+1..104+Enter；R2+←/→ 选动作、↑/↓ 家族、R2+L2/R3 播、R2+L3 预览；F/Esc 返回新 FSM，权重/位姿/相机保留）", flush=True)
                    return
                if ch in ("c", "C"):
                    toggle_view()
                    return
                # GLFW gives uppercase letters for letter keys (W/A/S/D/Q/E/G); handle_key uses lower-case.
                if fsm.handle_key(ch.lower()):
                    vstate["last_key"][0] = time.time()
            except Exception:
                pass

        def stdin_loop():
            try:
                import termios
                import tty as _tty
                fd = sys.stdin.fileno()
                old = termios.tcgetattr(fd)
                try:
                    _tty.setcbreak(fd)
                    while not vstate["stop"].is_set():
                        if vstate.get("paused"):
                            time.sleep(0.05)
                            continue
                        r, _, _ = select.select([sys.stdin], [], [], 0.1)
                        if r:
                            ch = sys.stdin.read(1)
                            if ch in ("f", "F"):
                                if not vstate["anymotion_switch"]:
                                    vstate["anymotion_switch"] = True
                                    print("[anymotion] F → 同进程 AnyMotion 模式（老 AS2-W 1.25ms plant；Y+1..104+Enter；R2+←/→ 选动作、↑/↓ 家族、R2+L2/R3 播、R2+L3 预览；F/Esc 返回新 FSM，权重/位姿/相机保留）", flush=True)
                                continue
                            if ch in ("c", "C"):
                                toggle_view()
                                continue
                            if ch and fsm.handle_key(ch.lower()):
                                vstate["last_key"][0] = time.time()
                finally:
                    termios.tcsetattr(fd, termios.TCSADRAIN, old)
            except Exception:
                pass

        win = viewer.launch_passive(fsm.sim.model, fsm.sim.data, key_callback=key_cb)
        try:
            win.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            if view["mode"] == "chase":
                _b = fsm.sim.root_xyz()
                _c = chase_camera_state(_b, fsm.sim.yaw(), None, 0.0)
                view["yaw_s"] = _c["yaw_s"]
                win.cam.azimuth = _c["azimuth"]; win.cam.elevation = _c["elevation"]; win.cam.distance = _c["distance"]
                win.cam.lookat[:] = _c["lookat"]
            else:
                win.cam.distance = 4.2
                win.cam.azimuth = 135.0
                win.cam.elevation = -20.0
            for fl in ("mjVIS_ACTUATOR", "mjVIS_JOINT", "mjVIS_CONTACTFORCE", "mjVIS_TENDON", "mjVIS_RANGEFINDER"):
                if hasattr(mujoco.mjtVisFlag, fl):
                    win.opt.flags[getattr(mujoco.mjtVisFlag, fl)] = 0
        except Exception:
            pass
        if hasattr(win, "set_texts"):
            print("[hud] 界面左上角实时显示当前运行模型 MODEL（切换模型/状态每拍更新；j/k/l/i/p/h 或手柄 D-pad↑）", flush=True)
        print("[view] mode=%s | c/C 或手柄 PS 切换 跟随狗头(chase: 狗头底部中央, 方位角=狗头yaw, lookat=狗头+前向%.2f, dist=%.1f, elev=%.0f) / 自由视角(free: 鼠标拖拽+滚轮)" % (
            view["mode"], VIEW_CHASE["ahead"], VIEW_CHASE["dist"], VIEW_CHASE["elev"]), flush=True)
        if sys.stdin.isatty():
            threading.Thread(target=stdin_loop, daemon=True).start()
            print("[keys] type in THIS terminal (no Enter); the viewer window steals WASD", flush=True)
        print(f"[keys] scene env/world_f160.xml (legacy terrain + F160 robot)  state {fsm.state}", flush=True)
        print("[anymotion] 内建入口（同进程/同窗口）：键盘 F 或手柄 R2+R3 → 新 FSM 关闭 viewer → 本进程内 AnyMotion 模式（老 AS2-W 1.25ms plant；新 FSM 权重/位姿/相机保留）→ F/Esc/关窗 → 重开新 FSM viewer 原状态；AnyMotion 内 Y+1..104+Enter / 手柄 R2+←/→ 选动作、R2+↑/↓ 家族、R2+L2（先R2再新扣L2）或 R2+R3 播放、R2+L3 预览、R2+□100 △82 ○70 L1 103 R1 94 直选；xc/手柄L3 相机 follow/chase/free", flush=True)
        ticklog = None
        if not args.no_log:
            try:
                log_path = args.log_csv or str(ROOT / "logs" / ("gui_%s.csv" % time.strftime("%Y%m%d_%H%M%S")))
                os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
                ticklog = TickLogger(log_path)
                print("[log] 每拍手柄+仿真 CSV（全量 %d 列, 50 Hz）-> %s" % (len(ticklog.cols), ticklog.path), flush=True)
                print("[log] 关闭 MuJoCo 窗口后终端会显示仿真 log 的完整保存地址（--console-log %s；path=地址+摘要[默认], full=地址+全部行×37列, summary=仅摘要, none=关闭）" % args.console_log, flush=True)
            except Exception as ex:
                print("[log] disabled (%s)" % ex, flush=True)
                ticklog = None
        else:
            print("[log] per-tick CSV disabled (--no-log): 关闭窗口后不会保存/打印仿真 log 地址", flush=True)
        prev_state = fsm.state
        hud_last = None
        hud_i = 0
        try:
            while win.is_running():
                t0 = time.time()
                now = time.time()
                actions_now = []
                if gp is not None:
                    for act in gp.take_actions():
                        actions_now.append(act)
                        if act == "camera":
                            toggle_view(now)
                        elif act == "anymotion":
                            if not vstate["anymotion_switch"]:
                                vstate["anymotion_switch"] = True
                                print("[anymotion] R2+R3 → 同进程 AnyMotion 模式（老 AS2-W 1.25ms plant；Y+1..104+Enter；R2+←/→ 选动作、↑/↓ 家族、R2+L2/R3 播、R2+L3 预览；F/Esc 返回新 FSM，权重/位姿/相机保留）", flush=True)
                        elif act == "stop":
                            fsm.stick[:] = 0.0
                            pad_suppress[0] = now + 0.35
                        elif fsm.handle_pad_action(act):
                            pad_suppress[0] = max(pad_suppress[0], now + 0.15)
                        vstate["last_key"][0] = now
                if vstate.get("anymotion_switch"):
                    break
                pc = gp.command() if (gp is not None and now >= pad_suppress[0]) else None
                if pc is not None:
                    fsm.stick[:] = pc
                    vstate["last_key"][0] = now
                elif now - vstate["last_key"][0] > 0.15 and np.abs(fsm.stick).max() > 0:
                    fsm.stick[:] = 0.0
                tel = fsm.step()
                p = fsm.sim.root_xyz()
                dt_cam = max(1e-3, time.time() - t0)
                if view["mode"] == "chase":
                    cs = chase_camera_state(p, fsm.sim.yaw(), view["yaw_s"], dt_cam)
                    view["yaw_s"] = cs["yaw_s"]
                    win.cam.azimuth = cs["azimuth"]; win.cam.elevation = cs["elevation"]; win.cam.distance = cs["distance"]
                    win.cam.lookat[0], win.cam.lookat[1], win.cam.lookat[2] = cs["lookat"]
                else:
                    win.cam.lookat[0] = float(p[0]); win.cam.lookat[1] = float(p[1]); win.cam.lookat[2] = float(p[2]) + 0.15
                hud_i += 1
                hud_armed = fsm.resume_model if getattr(fsm, "resume_after_getup", False) else ""
                hud_sig = (fsm.model, fsm.state, fsm.lane, tel.get("getup_phase", ""), hud_armed)
                if hud_sig != hud_last or hud_i % 10 == 0:
                    hud_last = hud_sig
                    try:
                        if hasattr(win, "set_texts"):
                            win.set_texts(build_hud_texts(
                                fsm.model, fsm.state, fsm.lane, cmd=tel.get("cmd", (0.0, 0.0, 0.0)),
                                upright=tel.get("upright", 1.0), z=tel.get("z", 0.0), t=tel.get("t", 0.0),
                                phase=tel.get("getup_phase", ""), armed_model=hud_armed))
                    except Exception as _hud_ex:
                        if not vstate.get("hud_err"):
                            vstate["hud_err"] = True
                            print("[hud] overlay error: %s" % _hud_ex, flush=True)
                win.sync()
                dt = time.time() - t0
                if ticklog is not None:
                    ax = {}
                    if gp is not None:
                        try:
                            with gp.lock:
                                ax = dict(gp.axes)
                        except Exception:
                            ax = {}
                    router = 0
                    if fsm.state == "FLATWALK":
                        try:
                            _pil = fsm.v454 if fsm.model == "v454" else fsm.v449
                            router = int(float(_pil.memory[0]) > 0.5)
                        except Exception:
                            router = 0
                    ticklog.write(wall_time=time.strftime("%H:%M:%S") + ".%03d" % int((time.time() % 1) * 1000),
                                  sim_t=round(fsm.t, 3), dt_loop=round(dt_cam, 4), state=fsm.state, prev_state=prev_state,
                                  model=fsm.model, lane=fsm.lane, x=tel["x"], y=tel["y"], z=tel["z"], yaw=tel["yaw"],
                                  upright=tel["upright"], tilt=tel["tilt"], vx=tel["vx"], vy=tel["vy"],
                                  cmd_vx=tel["cmd"][0], cmd_vy=tel["cmd"][1], cmd_wz=tel["cmd"][2],
                                  stick_vx=round(float(fsm.stick[0]), 3), stick_vy=round(float(fsm.stick[1]), 3), stick_wz=round(float(fsm.stick[2]), 3),
                                  pad_connected=int(gp is not None and gp.connected()),
                                  src=("pad" if pc is not None else ("stick" if float(np.abs(fsm.stick).max()) > 0 else "")),
                                  pad_vx=round(float(pc[0]), 3) if pc is not None else "",
                                  pad_vy=round(float(pc[1]), 3) if pc is not None else "",
                                  pad_wz=round(float(pc[2]), 3) if pc is not None else "",
                                  ax_lx=ax.get(0, ""), ax_ly=ax.get(1, ""), ax_rx=ax.get(3, ""), ax_l2=ax.get(2, ""),
                                  pad_actions=";".join(actions_now), view_mode=view["mode"],
                                  cam_az=round(float(win.cam.azimuth), 2), cam_el=round(float(win.cam.elevation), 2), cam_dist=round(float(win.cam.distance), 2),
                                  router_up=router, settle_left=int(fsm.settle_left))
                    prev_state = fsm.state
                if dt < CTRL_DT:
                    time.sleep(CTRL_DT - dt)
        finally:
            vstate["stop"].set()
            if ticklog is not None:
                ticklog.close()
                # ---- terminal display AFTER the MuJoCo window closes ----
                # default (--console-log path): show the COMPLETE save address of the full per-tick log.
                if args.console_log in ("path", "full"):
                    try:
                        sz = os.path.getsize(ticklog.path)
                    except Exception:
                        sz = -1
                    print("[log] ===== 仿真 LOG 保存地址（完整路径）=====", flush=True)
                    print("[log] 逐拍 CSV（全量，%d 行 x %d 列，%d bytes）: %s" % (ticklog.rows, len(ticklog.cols), sz, ticklog.path), flush=True)
                    print("[log] 摘要: " + ticklog.summary(), flush=True)
                    try:
                        out_target = os.readlink("/proc/self/fd/1")
                        if os.path.isfile(out_target):
                            print("[log] 终端/事件 log 保存地址: %s" % os.path.abspath(out_target), flush=True)
                        else:
                            print("[log] 终端/事件 log: 控制台滚动输出（%s，无单独文件；逐拍全量数据见上面的 CSV）" % out_target, flush=True)
                    except Exception:
                        pass
                    print("[log] ===========================================", flush=True)
                elif args.console_log == "summary":
                    print("[log] session summary: " + ticklog.summary(), flush=True)
                if args.console_log == "full":
                    try:
                        with open(ticklog.path, "r", encoding="utf-8") as fh:
                            body = fh.read()
                        print("===== FULL SIM LOG BEGIN (%d rows x %d cols; CSV header = column names) =====" % (ticklog.rows, len(ticklog.cols)), flush=True)
                        sys.stdout.write(body)
                        if not body.endswith("\n"):
                            sys.stdout.write("\n")
                        sys.stdout.flush()
                        print("===== FULL SIM LOG END (%d rows x %d cols) =====" % (ticklog.rows, len(ticklog.cols)), flush=True)
                    except Exception as ex:
                        print("[log] console full dump failed (%s); CSV kept at %s" % (ex, ticklog.path), flush=True)
            elif args.console_log in ("path", "full", "summary"):
                print("[log] --no-log：未保存逐拍 log（无保存地址）；仿真数据仅本次终端输出", flush=True)
            if gp is not None:
                try:
                    gp.stop()
                except Exception:
                    pass
            try:
                win.close()
            except Exception:
                pass
        if vstate.get("anymotion_switch"):
            print("[anymotion] 同进程切换 AnyMotion 模式（老 AS2-W 1.25ms plant；新 FSM 权重/位姿/相机保留）...", flush=True)
            try:
                run_anymotion_mode(_find_legacy_as2w_dir(), no_gamepad=args.no_gamepad, gamepad_dev=args.gamepad_dev, debug=args.gamepad_debug)
            except Exception as _ex:
                print("[anymotion] AnyMotion mode failed: %s" % _ex, flush=True)
                import traceback as _tb
                _tb.print_exc()
            print("[anymotion] AnyMotion 结束 → 返回新 FSM（权重/位姿/相机保留）", flush=True)
            continue
        break


if __name__ == "__main__":
    main()
