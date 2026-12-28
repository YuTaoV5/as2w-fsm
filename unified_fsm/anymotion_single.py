"""In-process single-window AnyMotion mode for the unified FSM (SIM_ONLY).

Why: AnyMotion v0.1.0 (release_v010) is only valid on the old AS2-W 1.25 ms Euler+pyramidal
torque plant.  Instead of launching the old `as2w_fsm.py` program in a separate window, this
module reuses the old FSM simulation + AnyMotion adapter **as a library inside the new FSM
process**.  The new FSM closes its F160-native viewer, this mode opens a viewer on the old
AS2-W plant (same process, one window at a time), and when the user returns (F / Esc / close
window) the new FSM viewer is reopened with its weight/pose/state preserved.

Controls in AnyMotion mode:
  Y + 1..104 + Enter       select a clip (also 100/94/82 direct keys via gamepad R2 layer)
  gamepad R2+←/→           browse clips; R2+↑/↓ family; R2+L2 (fresh L2) or R2+R3 play;
                            R2+L3 preview; R2+□100 △82 ○70 L1 103 R1 94 direct
  x / c / gamepad L3       camera: follow → chase → free
  F / Esc / close window   return to new FSM (weight/pose/state preserved)
"""

import math
import os
import select
import sys
import threading
import time
from pathlib import Path

import numpy as np


def _find_old_dir(old_dir=None):
    if old_dir and os.path.isfile(os.path.join(str(old_dir), "as2w_fsm.py")):
        return os.path.abspath(str(old_dir))
    here = os.path.dirname(os.path.abspath(__file__))
    for c in (os.environ.get("AS2W_LEGACY_DIR"), os.environ.get("AS2W_FSM_DIR"),
              os.path.abspath(os.path.join(here, "..")), "/home/robot/as2w_fsm",
              os.path.abspath(os.path.join(here, "..", "as2w_fsm")), "/home/robot/as2w_fsm"):
        if c and os.path.isfile(os.path.join(c, "as2w_fsm.py")) and os.path.isfile(os.path.join(c, "anymotion_fsm.py")):
            return os.path.abspath(c)
    return None


def _build_hud(title, state, clip, cam_mode, z, up, t, am_arm, digits, hint):
    import mujoco
    FS = mujoco.mjtFontScale
    GP = mujoco.mjtGridPos
    return [
        (FS.mjFONTSCALE_250, GP.mjGRID_TOPLEFT, "MODE  ANYMOTION  [AS2-W 1.25ms plant]", ""),
        (FS.mjFONTSCALE_150, GP.mjGRID_TOPRIGHT, "STATE  %s   %s   cam %s" % (state, clip, cam_mode), ""),
        (FS.mjFONTSCALE_150, GP.mjGRID_BOTTOMLEFT, hint, ""),
        (FS.mjFONTSCALE_150, GP.mjGRID_BOTTOMRIGHT,
         "z %.2f  up %.2f  t %.1fs  arm=%s  digits=%s" % (float(z), float(up), float(t), am_arm, digits or "", ""), ""),
        (FS.mjFONTSCALE_150, GP.mjGRID_TOP,
         "ANYMOTION in the SAME new-FSM process — F / Esc (or close window) returns to new FSM with weight/pose kept", ""),
    ]


def run_anymotion_mode(old_dir=None, no_gamepad=False, gamepad_dev=None, debug=False):
    """Run AnyMotion on the old AS2-W plant in this process (one window; returns on F/Esc/close)."""
    old_dir = _find_old_dir(old_dir)
    if old_dir is None:
        print("[anymotion] 找不到老 AS2-W 目录（需 as2w_fsm.py/anymotion_fsm.py/assets）；设 AS2W_LEGACY_DIR", flush=True)
        return False
    if old_dir not in sys.path:
        sys.path.insert(0, old_dir)
    os.chdir(old_dir)          # old modules/assets use relative paths (assets/anymotion, policies, flat/)
    import types
    import as2w_fsm as old
    from anymotion_pad import MotionPicker
    import mujoco
    import mujoco.viewer as viewer

    ns = types.SimpleNamespace(root=old_dir, model="flat/as2w_scene.xml", no_auto_glide=False, trick="sit",
                               flat_policy="v449", no_lateral_feedback=False, heading_assist=False,
                               no_heading_assist=False, no_f160_heading_hold=False)
    sim, skills = old.build(ns)
    fsm = old.FSM(sim, skills, "FACTORY_STAND")
    picker = MotionPicker(old_dir)
    CTRL_DT = float(getattr(old, "CTRL_DT", 0.02))
    print("[anymotion] 同进程 AnyMotion 模式（老 AS2-W 1.25ms plant）；F/Esc 或关窗返回新 FSM（权重/位姿/相机保留）", flush=True)
    print("[AnyMotion] Y + 1..104 + Enter | R2 + □100 △82 ○70 L1 103 R1 94 | Select=PASSIVE", flush=True)
    print("[AnyMotion] Hold R2: ←/→ browse ↑/↓ family L3 preview L2 or R3 play", flush=True)
    print("[view] camera: x / c / 手柄 L3 → follow(默认 az315 位置跟随) → chase(朝向跟随) → free(鼠标 + lookat 跟随)", flush=True)

    gp = None
    if not no_gamepad:
        try:
            gp = old.Gamepad(dev=gamepad_dev or None, debug=debug, verbose=True, unified_pad=True)
            gp.start()
        except Exception as ex:
            print("[pad] AnyMotion gamepad unavailable (%s)" % ex, flush=True)
            gp = None

    vstate = {"exit": False, "digits": None, "token": None, "lock": threading.Lock()}
    cam_state = {"mode": "follow", "yaw_s": None}

    def toggle_cam():
        nxt = {"follow": "chase", "chase": "free", "free": "follow"}[cam_state["mode"]]
        cam_state["mode"] = nxt
        cam_state["yaw_s"] = None
        try:
            if nxt == "follow":
                win.cam.azimuth = 315.0; win.cam.elevation = -18.0; win.cam.distance = 3.2
            elif nxt == "chase":
                win.cam.elevation = -27.0; win.cam.distance = 3.2
        except Exception:
            pass
        print("[view] camera -> %s  (follow固定方位跟随 → chase朝向跟随 → free鼠标自由+lookat跟随)" % nxt, flush=True)

    def handle_key(ch):
        if not ch:
            return
        low = ch.lower()
        if low in ("f", "\x1b"):
            vstate["exit"] = True
            print("[AnyMotion] return to new FSM", flush=True)
            return
        if low in ("x", "c"):
            toggle_cam()
            return
        if low == "y":
            vstate["digits"] = ""
            print("[AnyMotion] type 1..104 then Enter, Esc cancels", flush=True)
            return
        d = vstate["digits"]
        if d is not None:
            if low in "0123456789" and len(d) < 3:
                vstate["digits"] = d + low
            elif ch in ("\b", "\x7f"):
                vstate["digits"] = d[:-1]
            elif ch in ("\r", "\n"):
                vstate["digits"] = None
                if d:
                    vstate["token"] = d
            else:
                vstate["digits"] = None

    def key_cb(key):
        try:
            handle_key({257: "\n", 335: "\n", 259: "\b", 256: "\x1b"}.get(key, chr(key - 272 if 320 <= key <= 329 else key)))
        except Exception:
            pass

    def stdin_loop():
        try:
            import termios
            import tty as _tty
            fd = sys.stdin.fileno()
            old_attr = termios.tcgetattr(fd)
            try:
                _tty.setcbreak(fd)
                while not vstate["exit"]:
                    r, _, _ = select.select([sys.stdin], [], [], 0.1)
                    if r:
                        handle_key(sys.stdin.read(1))
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_attr)
        except Exception:
            pass

    win = viewer.launch_passive(sim.model, sim.data, key_callback=key_cb)
    try:
        win.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        win.cam.distance = 3.2; win.cam.azimuth = 315.0; win.cam.elevation = -18.0
        for fl in ("mjVIS_ACTUATOR", "mjVIS_JOINT", "mjVIS_CONTACTFORCE", "mjVIS_TENDON", "mjVIS_RANGEFINDER"):
            if hasattr(mujoco.mjtVisFlag, fl):
                win.opt.flags[getattr(mujoco.mjtVisFlag, fl)] = 0
    except Exception:
        pass
    if sys.stdin.isatty():
        threading.Thread(target=stdin_loop, daemon=True).start()

    t_start = time.time()
    try:
        while win.is_running() and not vstate["exit"]:
            t0 = time.time()
            req_token = vstate["token"]; vstate["token"] = None
            if gp is not None:
                try:
                    acts = picker.resolve(gp.take_actions())
                except Exception as ex:
                    print("[pad] resolve error: %s" % ex, flush=True); acts = []
                for act in acts:
                    if act and act.startswith("AM/"):
                        req_token = act[3:]
                    elif act == "camera":
                        toggle_cam()
                    elif act in ("stop", "reset", "passive"):
                        print("[AnyMotion] %s ignored in single-window mode (F/Esc returns to new FSM)" % act, flush=True)
                    elif act:
                        print("[AnyMotion] action %r ignored (use R2 layer or Y+number+Enter)" % (act,), flush=True)
            if req_token:
                try:
                    fsm.request("AM/" + str(req_token))
                except Exception as ex:
                    print("[AnyMotion] request %s ignored: %s" % (req_token, ex), flush=True)
            try:
                out = fsm.step(np.zeros(3))
                if getattr(sim, "self_stepped", False):
                    sim.self_stepped = False
                else:
                    sim.apply(out)
                    sim.step()
                sim.update_colors()
            except Exception as ex:
                print("[AnyMotion] step error: %s" % ex, flush=True)
                import traceback; traceback.print_exc()
                break
            try:
                p = sim.base_pos()
                dt_cam = max(1e-3, time.time() - t0)
                if cam_state["mode"] == "follow":
                    win.cam.azimuth = 315.0; win.cam.elevation = -18.0; win.cam.distance = 3.2
                    win.cam.lookat[0] = float(p[0]); win.cam.lookat[1] = float(p[1]); win.cam.lookat[2] = float(p[2])
                elif cam_state["mode"] == "chase":
                    _w, _x, _y, _z = [float(v) for v in sim.data.qpos[3:7]]
                    _yaw_d = math.degrees(math.atan2(2.0 * (_w * _z + _x * _y), 1.0 - 2.0 * (_y * _y + _z * _z)))
                    if cam_state["yaw_s"] is None:
                        cam_state["yaw_s"] = _yaw_d
                    else:
                        _d = (_yaw_d - cam_state["yaw_s"] + 180.0) % 360.0 - 180.0
                        cam_state["yaw_s"] += _d * min(1.0, dt_cam / 0.25)
                    win.cam.azimuth = float(cam_state["yaw_s"]); win.cam.elevation = -27.0; win.cam.distance = 3.2
                    win.cam.lookat[0] = float(p[0]); win.cam.lookat[1] = float(p[1]); win.cam.lookat[2] = float(p[2]) + 0.15
                else:
                    win.cam.lookat[0] = float(p[0]); win.cam.lookat[1] = float(p[1]); win.cam.lookat[2] = float(p[2]) + 0.15
            except Exception:
                pass
            try:
                if gp is not None:
                    picker.draw(win, sim.base_pos(), gp.r2, fsm)
            except Exception:
                pass
            try:
                if hasattr(win, "set_texts"):
                    clip = picker.title() if picker.names else "?"
                    txt = _build_hud("ANYMOTION", fsm.name, clip, cam_state["mode"], sim.base_pos()[2], sim.upright(),
                                     sim.data.time, fsm.am_arm, vstate["digits"],
                                     "SELECT  Y+1..104+Enter | R2+←/→ · ↑/↓ family · L2/R3 play · L3 preview · □100 △82 ○70 L1 103 R1 94 | cam x/c/L3 | F/Esc → new FSM")
                    win.set_texts(txt)
            except Exception as ex:
                if int(time.time() - t_start) < 3:
                    print("[hud] AnyMotion overlay warning: %s" % ex, flush=True)
            win.sync()
            dt = time.time() - t0
            if dt < CTRL_DT:
                time.sleep(CTRL_DT - dt)
    finally:
        vstate["exit"] = True
        if gp is not None:
            try:
                gp.stop()
            except Exception:
                pass
        try:
            win.close()
        except Exception:
            pass
        print("[AnyMotion] mode exited -> returning to new FSM (weight/pose state kept)", flush=True)
    return True
