"""AS2-W 合一模型 FSM — F160 原生仿真环境独立版 (SIM_ONLY).

独立的第二个 FSM：环境资产全部来自 F160 交付包 (`env/robot.xml` + `env/meshes/` +
harness 合同 `env/harness_mj.py`)，**不导入旧 `as2w_fsm.py` / 旧 Y23 机器人 / 旧世界**。
状态机仍严格"无场景逻辑"：无 approach 对正/居中、无楼梯/地形识别、无自动接管、无自动停顶、
无世界坐标门控。状态只由按键、摇杆、机身姿态(upright)与时间决定；轮载用交付
`contact_scan()`（轮 vs 世界 body 0；本世界的地形全部在 world body 0，与 F160 评测一致）。

Plant = F160 交付合同：
  * `env/robot.xml`（27.512 kg、5 ms、implicitfast、elliptic、impratio 10、armature 0.01、
    frictionloss 0.5/0.15、圆柱+STL 轮碰撞、base/legs μ0.35/solref 0.02、脚 μ1.0/solref 0.007）
  * 世界 `env/world_f160.xml`：由 `env/world.py` 从 F160 robot.xml 生成，地板/台阶 μ1.0、
    solref 0.007、contype/conaff 1、全部地形在 world body 0（同 harness `scene_stairs_up` 规则）。
  * F160 合同：342 obs / 16 act（`models/f160_v453/policy.onnx`，SHA 校验），ONNX 内已烘
    腿 EMA 0.6 + 轮 cap ±0.7558；摆腿软限位（轮载<5 N → thigh≤1.20、calf≥−2.65）；
    腿 kp55/kd2、轮 kp0/kd2、effort 60/60/90/15；30 拍零指令 settle。

合一模型（当前 1 个，模型注册表 + 按键选择）：
  F160 (v453) : 摇杆前推直行/上楼；stick vx∈[0,1.2]→F160 vx∈[0,0.45]（满 W=0.45，训练/合同
                楼梯速度域 0.30–0.45）；vy/wz 不送 F160；航向保持只用机身 yaw 相对进入瞬间
                yaw：wz=clip(1.0*(heading_ref−yaw), ±0.6)；`--no-heading` 可关。

状态：
  READY         : lane 重置后的初始就绪态——**冻结在 F160 标准 reset 姿态**（H.DEFAULT_POS + RESET_Z，不推进物理）。
                  等待多久都不改变初始状态，保证 F160 的 30 拍 settle 从与评测完全一致的 reset 姿态开始。
                  `v`/R3 或前推 W → F160WALK；`0` → PASSIVE；R/数字键 → 重新 READY。
  F160WALK      : 从 READY 按 `v`/R3 或前推 W 进入；先 30 拍零指令 settle（合同）再走。
                  `v`/R3 再按一次或 `8`/O → FACTORY_STAND；`0`/Select → PASSIVE；R/数字键 → READY。
  FACTORY_STAND : 动态站定（H.DEFAULT_POS 保持，腿 kp200/kd4；轮 kd2）。走行中按 `8`/O 或 `v` 进入；在顶平台实测稳。
                  **从 FACTORY_STAND 不能直接再走**（F160 对起始姿态敏感）：先按 lane 数字键或 R 回 READY，
                  再 v/W。`0` → PASSIVE；lane 键/R → READY。
  PASSIVE       : 零力矩阻尼（目标=当前关节角/轮 0）；R/数字键 → READY（无 GETUP 策略）。
  保护：F160WALK/FACTORY_STAND 中 upright<0.53 → PASSIVE（本体可观测保护，无场景数据）。

按键：
  W/S/A/D/Q/E = stick vx+1.2/−0.8, vy±0.4, wz±0.8（F160 只取 vx≥0，其余不送；A/D/Q/E 无效但有记录）
  space = 松杆（F160 零杆仍前移 ~0.47 m/s，不是停车！停车按 8/O 或 0）；v/R3 = F160 开/关
  8/O = 站定(FACTORY_STAND)   0/Select = PASSIVE   R = 重置当前 lane 回 READY
  1..7,9 = 重置到 lane 起点(READY)：1=native4 2=native10 3=lab 4=long 5=flightB 6=flightC 7=wide 9=flat
  （lane 预设是"用户显式选择起点"的重置键，不是自动识别/对正；step/走行逻辑完全不读 x/y/楼梯表）
  F160 不能倒车/转向/横移/零杆停车：到顶/要停按 8（站定）或 0（被动），或 R/数字键重置。
"""
import argparse
import json
import math
import os
import select
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
ENV_DIR = ROOT / "env"
MODEL_DIR = ROOT / "models" / "f160_v453"
POLICY_PATH = MODEL_DIR / "policy.onnx"
sys.path.insert(0, str(ENV_DIR))

import mujoco  # noqa: E402
import harness_mj as H  # noqa: E402
from world import LANES, LANE_KEYS, WORLD_XML, build_world, lane_top  # noqa: E402

CTRL_DT = 0.02
DEFAULT_LANE = "native4"
FWD_MAX = 0.45            # full W -> F160 vx 0.45 (contract trained stair range 0.30-0.45)
HEADING_GAIN = 1.0
HEADING_CLIP = 0.6
SETTLE_TICKS = 30
STAND_KP = 200.0          # dynamic FACTORY_STAND hold (stiff, stays near reset pose)
STAND_KD = 4.0
WALK_KP = 55.0            # F160 contract PD (walking state)
WALK_KD = 2.0
TILT_PASSIVE = 0.53
CONTRACT = "stair_r1_cmd1"
MODEL_NAME = "F160"
POLICY_SHA256 = "c7bb0577191692e352d6ef3a21c9a69ccd291ca2acc1cf1577c804dd83ce22fb"

LEG_EFFORT = {"hip": 60.0, "thigh": 60.0, "calf": 90.0, "foot": 15.0}


def sha256_file(path):
    import hashlib
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


class F160UnifiedFSM:
    """按键选择的合一模型 FSM（当前 F160）。控制流不含任何场景/世界坐标判断。"""

    def __init__(self, lane=DEFAULT_LANE, fwd_max=FWD_MAX, heading_gain=HEADING_GAIN, heading_clip=HEADING_CLIP,
                 stand_kp=STAND_KP, stand_kd=STAND_KD, policy_path=None, world_path=None, verify_sha=True):
        if verify_sha:
            got = sha256_file(str(policy_path or POLICY_PATH))
            if got != POLICY_SHA256:
                raise RuntimeError("F160 policy SHA mismatch: %s != %s" % (got, POLICY_SHA256))
        build_world()
        self.sim = H.StrictRunner(str(world_path or WORLD_XML), H.CONTRACTS[CONTRACT])
        self.pilot = H.ExpertPilot(self.sim, str(policy_path or POLICY_PATH), self.sim.contract)
        self.contract = self.sim.contract
        self.fwd_max = float(fwd_max)
        self.heading_gain = float(heading_gain)
        self.heading_clip = float(heading_clip)
        self.stand_kp = float(stand_kp)
        self.stand_kd = float(stand_kd)
        self.stick = np.zeros(3)
        self.state = "FACTORY_STAND"
        self.lane = DEFAULT_LANE
        self.settle_left = 0
        self.heading_ref = None
        self.walk_t = 0.0
        self.t = 0.0
        self.falls = 0
        self.n_passive_guard = 0
        self._last_hint = -9.0
        self._set_leg_gains(self.stand_kp, self.stand_kd)
        self.reset_lane(lane, quiet=True)

    # ------------------------------------------------------------ helpers (body-observable only)
    def _upright(self):
        g = self.sim.parts()[1]
        return float(-g[2])

    def _yaw(self):
        return float(self.sim.yaw())

    def _set_leg_gains(self, kp, kd):
        for n in H.LEGS:
            aid = self.sim.aid[n]
            self.sim.model.actuator_gainprm[aid, 0] = kp
            self.sim.model.actuator_biasprm[aid, 1] = -kp
            self.sim.model.actuator_biasprm[aid, 2] = -kd
            self.sim.model.actuator_forcerange[aid] = [-LEG_EFFORT[n.split("_")[-1]], LEG_EFFORT[n.split("_")[-1]]]

    def _apply_stand(self):
        """Dynamic stand hold: H.DEFAULT_POS with kp200/kd4 legs (wheels kd2 at 0)."""
        self.sim.apply_targets(H.DEFAULT_POS.copy(), np.zeros(16))
        self.sim.step(4)

    def _apply_passive(self):
        """Zero PD torque: target = current joint angles, wheel velocity 0 (damping only)."""
        self.sim.apply_targets(self.sim.get_q(), np.zeros(16))
        self.sim.step(4)

    def _apply_walk(self, cmd):
        self.pilot.step(cmd)

    # ------------------------------------------------------------ state transitions (keys / tilt / stick only)
    def reset_lane(self, name, yaw_deg=0.0, quiet=False):
        """Explicit user reset: place robot at the preset start of a lane (NOT automatic alignment)."""
        if name not in LANES:
            raise KeyError("unknown lane %r (lanes: %s)" % (name, ",".join(LANES)))
        g = LANES[name]
        self.sim.reset(x=float(g["x0"]), y=float(g["y"]), z=H.RESET_Z, yaw=math.radians(yaw_deg))
        # make every reset an order-independent fresh rollout: StrictRunner.reset does not
        # clear ctrl / qacc_warmstart / time, and a stale ctrl makes mj_forward seed a different
        # solver warmstart (observable on the narrow flightB/flightC lanes).
        try:
            d = self.sim.data
            d.ctrl[:] = 0.0
            d.qacc[:] = 0.0
            d.qacc_warmstart[:] = 0.0
            d.qfrc_applied[:] = 0.0
            d.xfrc_applied[:] = 0.0
            d.time = 0.0
            mujoco.mj_forward(self.sim.model, d)
        except Exception:
            pass
        self.pilot.reset()
        self.lane = name
        self.state = "READY"
        self.settle_left = 0
        self.heading_ref = None
        self.walk_t = 0.0
        self.stick[:] = 0.0
        self._set_leg_gains(self.stand_kp, self.stand_kd)
        # READY is frozen at the exact F160 reset pose (no physics ticks): waiting here does not
        # change the start state, so the contract 30-zero-cmd settle always starts identically.
        if not quiet:
            print("[lane] %s start=(%.2f,%.2f) yaw=%+.1f state=READY (frozen reset pose; v/W to walk)" % (name, g["x0"], g["y"], yaw_deg), flush=True)

    def _enter_stand(self, why="key"):
        if self.state in ("FACTORY_STAND", "READY"):
            return
        if self.state == "PASSIVE":
            print("[model] passive: press R or a lane key to reset to READY (no GETUP policy in F160 env)", flush=True)
            return
        self.state = "FACTORY_STAND"
        self.settle_left = 0
        self.heading_ref = None
        self.walk_t = 0.0
        self._set_leg_gains(self.stand_kp, self.stand_kd)
        print("[model] -> FACTORY_STAND (%s)  [stand hold DEFAULT_POS kp%.0f/kd%.0f]" % (why, self.stand_kp, self.stand_kd), flush=True)

    def _enter_walk(self, why="key"):
        if self.state == "F160WALK":
            return True
        if self.state != "READY":
            if self.t - self._last_hint > 1.0:
                self._last_hint = self.t
                print("[model] F160 start needs READY: press R or a lane key first (state=%s)" % self.state, flush=True)
            return False
        self._set_leg_gains(WALK_KP, WALK_KD)
        self.pilot.reset()
        self.heading_ref = self._yaw()
        self.settle_left = SETTLE_TICKS
        self.walk_t = 0.0
        self.state = "F160WALK"
        print("[model] -> 合一模型 F160WALK (%s)  [vx_max=%.2f; settle=%d; W=前推, 8=站定, 0=被动, v=回站]" % (
            why, self.fwd_max, SETTLE_TICKS), flush=True)
        return True

    def _enter_passive(self, why="key"):
        if self.state == "PASSIVE":
            return
        if self.state == "F160WALK":
            self.falls += 1
        self.state = "PASSIVE"
        self.settle_left = 0
        self.heading_ref = None
        print("[model] -> PASSIVE (%s)  [zero-torque damping; R/lane key=reset, 8=try stand]" % why, flush=True)

    def request(self, name):
        """State request by name (keys/script/tests).  Names: F160WALK/FACTORY_STAND/PASSIVE/RESET/LANE:<lane>/<lane>."""
        if name is None:
            return self.state
        n = str(name).strip()
        if n.upper() in ("RESET", "R"):
            self.reset_lane(self.lane)
            return self.state
        if n.startswith("LANE:"):
            self.reset_lane(n.split(":", 1)[1])
            return self.state
        if n in LANES:
            self.reset_lane(n)
            return self.state
        u = n.upper()
        if u in ("F160", "F160WALK", "WALK", "V"):
            self._enter_walk("request")
        elif u in ("FACTORY_STAND", "STAND", "FS", "8"):
            self._enter_stand("request")
        elif u in ("PASSIVE", "0"):
            self._enter_passive("request")
        else:
            print("[key] unknown request %r" % name, flush=True)
        return self.state

    def handle_key(self, ch):
        """Single keyboard character.  Returns True if it was a meaningful key."""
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
                self._enter_walk("key v")
        elif ch in ("8", "o", "O"):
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
        """Advance one 20 ms control tick.  Only keys/stick, body upright, time and policy obs are used."""
        self.t += CTRL_DT
        if stick is not None:
            self.stick = np.asarray(stick, dtype=float)
        up = self._upright()
        if self.state not in ("PASSIVE", "READY") and up < TILT_PASSIVE:
            self.n_passive_guard += 1
            self._enter_passive("upright<%.2f guard" % TILT_PASSIVE)
        if self.state == "READY":
            if self.stick[0] > 0.02:
                self._enter_walk("stick W")
            if self.state == "READY":
                # frozen exactly at the F160 reset pose (waiting does not perturb the start state)
                return self.telemetry()
        if self.state == "FACTORY_STAND" and self.stick[0] > 0.02:
            self._enter_walk("stick W")
        if self.state == "F160WALK":
            self.walk_t += CTRL_DT
            if self.settle_left > 0:
                cmd = (0.0, 0.0, 0.0)
                self.settle_left -= 1
            else:
                vx = float(np.clip(self.stick[0], 0.0, 1.2)) * (self.fwd_max / 1.2)
                wz = 0.0
                if self.heading_gain > 0.0 and self.heading_ref is not None:
                    wz = float(np.clip(self.heading_gain * (self.heading_ref - self._yaw()), -self.heading_clip, self.heading_clip))
                cmd = (vx, 0.0, wz)
            self._apply_walk(cmd)
        elif self.state == "PASSIVE":
            self._apply_passive()
        else:
            self._apply_stand()
        return self.telemetry()

    def telemetry(self):
        """Logging/UI only (never used for control decisions)."""
        p = self.sim.root_xyz()
        return dict(state=self.state, lane=self.lane, t=round(self.t, 3), x=round(float(p[0]), 4), y=round(float(p[1]), 4),
                    z=round(float(p[2]), 4), yaw=round(self._yaw(), 4), upright=round(self._upright(), 4),
                    tilt=round(float(self.sim.tilt_deg()), 2), vx=round(float(self.sim.vel_body()[0]), 3),
                    settle_left=int(self.settle_left), fwd_max=self.fwd_max)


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
    """Headless deterministic script: "STATE:secs,..." with stick=cmd while state==F160WALK."""
    if lane is not None:
        fsm.reset_lane(lane)
    rows = []
    for state, dur in _parse_script(script):
        fsm.request(state)
        n = int(round(dur / CTRL_DT))
        ups = []
        for _ in range(n):
            st = np.asarray(cmd, float) if fsm.state == "F160WALK" else np.zeros(3)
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


def main():
    ap = argparse.ArgumentParser(description="AS2-W 合一模型 FSM — F160 原生仿真环境独立版 (SIM_ONLY)")
    ap.add_argument("--lane", default=DEFAULT_LANE, choices=list(LANES))
    ap.add_argument("--yaw", type=float, default=0.0, help="initial yaw offset at the lane start, degrees (e.g. 10 or -10)")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--script", default=None, help='e.g. "F160WALK:3.8,FACTORY_STAND:2.0"')
    ap.add_argument("--cmd", default="1.2,0,0", help="stick (vx,vy,wz) during F160WALK segments / headless run")
    ap.add_argument("--seconds", type=float, default=5.0, help="headless run length when no --script")
    ap.add_argument("--fwd-max", type=float, default=FWD_MAX, help="full-W F160 vx (default 0.45 = trained stair range max)")
    ap.add_argument("--no-heading", action="store_true", help="disable body-yaw heading hold (wz=0)")
    ap.add_argument("--stand-kp", type=float, default=STAND_KP)
    ap.add_argument("--stand-kd", type=float, default=STAND_KD)
    ap.add_argument("--policy", default=str(POLICY_PATH))
    ap.add_argument("--world", default=str(WORLD_XML))
    ap.add_argument("--list-lanes", action="store_true")
    args = ap.parse_args()
    if args.list_lanes:
        for nm, g in LANES.items():
            t = lane_top(nm)
            print("%-9s start=(%.2f,%.2f) first=%.2f risers=%s tread=%.2f width=%.1f plat=[%.2f,%.2f] top=%.2f" % (
                nm, g["x0"], g["y"], g["first"], g["risers"], g["tread"], g["width"], t["plat0"], t["plat1"], t["top_h"]))
        return
    build_world()
    fsm = F160UnifiedFSM(lane=args.lane, fwd_max=args.fwd_max, heading_gain=0.0 if args.no_heading else HEADING_GAIN,
                         stand_kp=args.stand_kp, stand_kd=args.stand_kd, policy_path=args.policy, world_path=args.world)
    if args.yaw != 0.0:
        fsm.reset_lane(args.lane, yaw_deg=args.yaw)
    print("[unified] 合一模型 FSM · F160-native 独立版 (SIM_ONLY) | world=%s" % os.path.relpath(str(args.world or WORLD_XML), str(ROOT)), flush=True)
    print("[plant] F160 env: robot.xml 27.512 kg · 5 ms implicitfast/elliptic/impratio10 · kp55/kd2 · armature .01 · frictionloss .5/.15 · cyl+mesh wheel", flush=True)
    print("[model] F160 v453 (v453_rlfix_l28_broad_s601 m160) 342 obs / 16 act · policy SHA c7bb0577…ce22fb · fwd_max=%.2f" % args.fwd_max, flush=True)
    print("[f160] settle=%d ticks · heading_hold=%s (gain=%.1f clip=%.1f, body yaw only) · stand kp%.0f/kd%.0f" % (
        SETTLE_TICKS, "on" if not args.no_heading else "off", 0.0 if args.no_heading else HEADING_GAIN, HEADING_CLIP, args.stand_kp, args.stand_kd), flush=True)
    print("[keys] 1=native4 2=native10 3=lab 4=long 5=flightB 6=flightC 7=wide 9=flat R=重置当前lane(READY) | v/R3=开始/停 F160 8/O=站定 0=被动 | W/S/A/D/Q/E stick (F160只取vx≥0) space=松杆(不停!) | lane键=用户显式选起点(不是自动对正)", flush=True)
    print("[lane] %s start=(%.2f,%.2f) state=%s | READY=冻结在F160 reset姿态(等待不改变初始状态); 无场景自动逻辑: 无人为键则不切换/不对正/不停顶" % (
        args.lane, LANES[args.lane]["x0"], LANES[args.lane]["y"], fsm.state), flush=True)

    cmd = np.array([float(x) for x in args.cmd.split(",")], float)
    if args.script:
        run_script(fsm, args.script, cmd, lane=None)
        return
    if args.headless:
        n = int(round(args.seconds / CTRL_DT))
        for _ in range(n):
            st = cmd if fsm.state == "F160WALK" else np.zeros(3)
            fsm.step(st)
        print("[tele] " + json.dumps(fsm.telemetry(), ensure_ascii=False), flush=True)
        return

    # ------------------------------------------------------------ GUI (passive viewer + terminal keys)
    import mujoco.viewer as viewer
    viewer_state = {"win": None, "last_key": [0.0], "stop": threading.Event()}

    def key_cb(key):
        try:
            ch = chr(key)
            if fsm.handle_key(ch):
                viewer_state["last_key"][0] = time.time()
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
                while not viewer_state["stop"].is_set():
                    r, _, _ = select.select([sys.stdin], [], [], 0.1)
                    if r:
                        ch = sys.stdin.read(1)
                        if ch and fsm.handle_key(ch):
                            viewer_state["last_key"][0] = time.time()
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old)
        except Exception:
            pass

    win = viewer.launch_passive(fsm.sim.model, fsm.sim.data, key_callback=key_cb)
    viewer_state["win"] = win
    try:
        win.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        win.cam.distance = 5.0
        win.cam.azimuth = 135.0
        win.cam.elevation = -20.0
        for fl in ("mjVIS_ACTUATOR", "mjVIS_JOINT", "mjVIS_CONTACTFORCE", "mjVIS_TENDON", "mjVIS_RANGEFINDER"):
            if hasattr(mujoco.mjtVisFlag, fl):
                win.opt.flags[getattr(mujoco.mjtVisFlag, fl)] = 0
    except Exception:
        pass
    if sys.stdin.isatty():
        threading.Thread(target=stdin_loop, daemon=True).start()
        print("[keys] type in THIS terminal (no Enter); the viewer window steals WASD", flush=True)
    print(f"[keys] scene {os.path.relpath(str(WORLD_XML), str(ROOT))}  state {fsm.state}", flush=True)
    try:
        while win.is_running():
            t0 = time.time()
            # keyboard virtual stick auto-release: no key event for 0.15 s -> stick 0.
            # (F160 zero stick still creeps: this releases W, it does NOT brake.)
            if time.time() - viewer_state["last_key"][0] > 0.15 and np.abs(fsm.stick).max() > 0:
                fsm.stick[:] = 0.0
            tel = fsm.step()
            p = fsm.sim.root_xyz()
            win.cam.lookat[0] = float(p[0])
            win.cam.lookat[1] = float(p[1])
            win.cam.lookat[2] = float(p[2]) + 0.15
            win.sync()
            dt = time.time() - t0
            if dt < CTRL_DT:
                time.sleep(CTRL_DT - dt)
    finally:
        viewer_state["stop"].set()
        try:
            win.close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
