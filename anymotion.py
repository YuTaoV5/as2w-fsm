#!/usr/bin/env python3
"""AS2-W 官方 AnyMotion 独立脚本（104 个动作，长程；播完不回起点）。

架构（2026-12-16 用户决定）：
  * FSM 脚本 `as2w_fsm.py` 用**原本 FSM 本体配置**：我们的世界地图 + 我们的 Y23 机器人 +
    原 FSM 环境/增益/控制（`flat/as2w_scene.xml`）。AnyMotion 不再塞进 FSM。
  * 本脚本**单独**在**官方 mjlab 场景**（`assets/anymotion/scene.xml` = 官方 AS2-W 机器人 +
    官方环境/PD/PMSM；mujoco 3.2.3 自动回退到逐字节同物理的 `scene_323.xml` 副本）里跑
    官方 AnyMotion 104 个动作（obs_hist[1,10,60]+goal[1,470] -> action[1,16]，严格指标
    与官方一致；104/104 tracked & strict）。

长程（2026-12-16 用户要求：不要播完回原位置）：
  * 播完**不回起点、不 park、不重置**；机器人停在 clip 结束位置。
  * 下一个 clip 以**当前机器人位置**为锚点（anchor = 当前 root xy；第一个 clip 用
    `--start`，默认 (0,0)），把该 clip 的 reference 第 0 帧姿态放到锚点上再播；每个
    clip 的 strict 指标仍相对自己的锚点计算（所以 104 个动作的 strict 语义不变）。
    位置逐 clip 累积（长程/连续/循环），官方场景是无限平面，不会碰边界/障碍。
  * 全部播完/退出后机器人留在终点；不会回起点（除非显式按 `R` / Start 复位）。
  * 队列、循环（整段序列循环，或单动作循环）、重复、上一下一、家族切换、104 全队列。

用法：
  ./run_anymotion.sh                                  # 窗口 + 键盘/手柄（先空站，等输入）
  ./run_anymotion.sh --all --loop                     # 104 全循环长程（窗口）
  ./run_anymotion.sh --clips 100,2,103 --cycles 3     # 指定序列 3 轮（位置累积）
  ./run_anymotion.sh --all --headless --out /tmp/any.csv --compare eval/anymotion/official_skills.csv
  ./run_anymotion.sh --all --cycles 10 --headless     # 长程 1040 clip 批量
  ./run_anymotion.sh --list
  /home/robot/venvs/mujoco/bin/python anymotion.py --clips 59 --cycles 10 --headless

按键（终端或窗口，窗口按键由 GLFW 回调送入）：
  数字+回车 = 播放/排队该编号（1-104）；Backspace 改输入；a = 把 104 全排队；
  z = 循环开关；r = 重放上一动作；n / p = 下一个 / 上一个；f = 下一家族；
  s = 停止当前并清空队列（机器人留在原地）；空格 = 暂停/继续；
  R = 显式回到 --start 起点（仅终端大写 R；不自动发生）；? = 列表；q/Esc = 退出。
手柄（DualSense，自动识别；--no-gamepad 关闭）：
  R2 + □△○×L1R1 = 直选 6 个代表；R2+←/→ = 上/下一个；R2+↑/↓ = 上/下一家族；
  R2+R3 = 重放；R2+L3 / L3 = 列表；L2+R3 = 循环开关；R3 = 重放；
  X / PS / Select = 停止当前并清空队列；Start = 显式回起点。
SIM_ONLY：仅 MuJoCo 仿真回放；不下发 LowCmd、不碰真机。
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))

from anymotion_core import OfficialAnyMotion, load_meta  # noqa: E402

ANYMOTION_PAD = (2, 100, 103, 1, 3, 96)   # R2+□△○×L1R1（与旧 FSM 组合键一致）
MAX_QUEUE = 256


def parse_clip_list(text, clips):
    """'100,2,103' / 'Q2Q_jump,2' -> [100, 2, 103] (clips: 1-based list of names)."""
    out = []
    for tok in text.replace(";", ",").replace(" ", ",").split(","):
        tok = tok.strip()
        if not tok:
            continue
        if tok.isdigit():
            idx = int(tok)
        elif tok in clips:
            idx = clips.index(tok) + 1
        else:
            raise SystemExit(f"[any] 无法识别的 clip: {tok!r}（用编号 1-104 或 clip 名）")
        if not (1 <= idx <= len(clips)):
            raise SystemExit(f"[any] 编号超出范围 1..{len(clips)}: {idx}")
        out.append(idx)
    return out


class AnyMotionSession:
    def __init__(self, root=ROOT, scene="", start=(0.0, 0.0), quiet=False):
        import mujoco
        self.mj = mujoco
        self.root = Path(root).resolve()
        self.quiet = quiet
        self.start = (float(start[0]), float(start[1]))
        self.scene_path, self.m = self._load_model(scene)
        self.d = mujoco.MjData(self.m)
        self.player = OfficialAnyMotion(mujoco, self.m, self.d, self.root)
        self.meta = self.player.meta
        self.clips = list(self.player.clips)
        self.n = len(self.clips)
        self.fam_order = []
        self.fam_first = {}
        for i in range(1, self.n + 1):
            fam = self.player.clip_info(i)["family"]
            if fam not in self.fam_first:
                self.fam_order.append(fam)
                self.fam_first[fam] = i
        # long-horizon state
        self.queue = []
        self.loop = False
        self.active = False
        self.cur = None
        self.last = None
        self.anchor = None
        self.results = []
        self.anchors = []
        self.path_m = 0.0
        self.sim_time = 0.0
        self.paused = False
        self.running = True
        self.buf = ""
        self.cursor = 2
        self.last_end = None
        self._reset_to_start()

    # ---- setup helpers
    def _load_model(self, scene):
        a = self.root / "assets" / "anymotion"
        if scene:
            p = Path(scene)
            try:
                return p, self.mj.MjModel.from_xml_path(str(p))
            except Exception as e:
                raise SystemExit(f"[any] 加载场景失败 {p}: {type(e).__name__}: {e}")
        err = None
        for name in ("scene.xml", "scene_323.xml"):
            p = a / name
            try:
                return p, self.mj.MjModel.from_xml_path(str(p))
            except Exception as e:
                err = e
        raise SystemExit(f"[any] 官方 AnyMotion 场景加载失败: {type(err).__name__}: {err}")

    def _root_xy(self):
        rq = self.player.rq
        return float(self.d.qpos[rq]), float(self.d.qpos[rq + 1])

    def _reset_to_start(self):
        d, p = self.d, self.player
        q = np.array(self.meta["q0"], float)
        d.qpos[p.rq:p.rq + 3] = [self.start[0], self.start[1], float(self.meta["init_height"])]
        d.qpos[p.rq + 3:p.rq + 7] = [1.0, 0.0, 0.0, 0.0]
        d.qvel[p.rd:p.rd + 6] = 0.0
        d.qpos[p.qadr] = q
        d.qvel[p.dadr] = 0.0
        d.ctrl[p.aidx] = 0.0
        for i, j in enumerate(p.legs):
            d.ctrl[p.aidx[j]] = q[j]
        self.mj.mj_forward(self.m, d)
        d.qacc_warmstart[:] = 0.0
        p.reset_state()
        self.active = False
        self.cur = None
        self.anchor = None
        self.last_end = None

    # ---- clip navigation
    def clip_info(self, idx):
        return self.player.clip_info(idx)

    def nav_base(self):
        """Base index for next/prev/family: current clip if playing; else last queued
        (cursor) when a queue is pending; else last played; else the cursor."""
        if self.cur:
            return int(self.cur)
        if self.queue:
            return int(self.cursor)
        return int(self.last or self.cursor or 2)

    def next_idx(self, idx, step=1):
        return 1 + ((int(idx) - 1 + int(step)) % self.n)

    def next_family(self, idx, step=1):
        fam = self.clip_info(idx)["family"]
        k = self.fam_order.index(fam)
        fam2 = self.fam_order[(k + int(step)) % len(self.fam_order)]
        return self.fam_first[fam2]

    # ---- queue / mode controls
    def request(self, idx, front=False):
        idx = int(idx)
        info = self.clip_info(idx)
        if info is None:
            print(f"[any] 编号无效: {idx}（1-{self.n}；? 看列表）", flush=True)
            return False
        self.cursor = idx
        if len(self.queue) >= MAX_QUEUE:
            print(f"[any] 队列已满（{MAX_QUEUE}），忽略 #{idx}", flush=True)
            return False
        (self.queue.insert(0, idx) if front else self.queue.append(idx))
        if not self.quiet:
            state = "playing" if self.active else "queued"
            print(f"[any] {state} #{idx} {info['clip']} ({info['family']}, {info['frames']}f)  "
                  f"queue={len(self.queue)} loop={'on' if self.loop else 'off'}"
                  + ("" if self.active else "  (以当前位置为锚点开始)"), flush=True)
        return True

    def enqueue_all(self):
        for i in range(1, self.n + 1):
            self.queue.append(i)
        print(f"[any] queued all {self.n} clips (queue={len(self.queue)})", flush=True)

    def toggle_loop(self):
        self.loop = not self.loop
        print(f"[any] loop {'ON（整段队列循环；单动作队列=原地重复该动作）' if self.loop else 'OFF'}  "
              f"queue={len(self.queue)}", flush=True)

    def repeat_last(self):
        if self.last:
            self.request(self.last)
        else:
            print("[any] 还没有播过动作", flush=True)

    def stop(self, clear=True, reason=""):
        was = self.active
        if was:
            self.player.reset_state()
        self.active = False
        self.cur = None
        if clear:
            self.queue.clear()
        print(f"[any] stop{f' ({reason})' if reason else ''}: robot stays at "
              f"({self._root_xy()[0]:+.2f},{self._root_xy()[1]:+.2f})"
              + ("（当前动作中断；下一次从此位置为锚点）" if was else ""), flush=True)

    def reset_start(self):
        self.queue.clear()
        self.active = False
        self.cur = None
        self._reset_to_start()
        print(f"[any] reset to start ({self.start[0]:+.2f},{self.start[1]:+.2f}) — 仅显式复位", flush=True)

    # ---- one clip start / one control frame
    def _pick_anchor(self):
        if self.anchor is None or self.last_end is None:
            return self.start
        return self._root_xy()

    def _start_next(self):
        if not self.queue:
            return False
        idx = int(self.queue.pop(0))
        anchor = self._pick_anchor()
        info = self.player.place(idx, anchor)
        self.active = True
        self.cur = idx
        self.last = idx
        self.anchor = anchor
        self.anchors.append(anchor)
        if not self.quiet:
            print(f"[any] start #{idx} {info['clip']} ({info['family']}, {info['frames']}f) "
                  f"at anchor ({anchor[0]:+.2f},{anchor[1]:+.2f})  queue={len(self.queue)} "
                  f"loop={'on' if self.loop else 'off'}", flush=True)
        return True

    def tick_frame(self):
        """Advance one 50 Hz frame (4 x 5 ms official physics) if active/queued."""
        if self.paused:
            return
        if not self.active:
            if not self.queue:
                return
            if not self._start_next():
                return
        p, d = self.player, self.d
        p.begin_frame()
        for _ in range(self.meta["dec"]):
            p.pre_step()
            self.mj.mj_step(self.m, d)
            p.post_step()
        self.sim_time += self.meta["dec"] * self.meta["dt"]
        if not p.end_frame():
            return
        m = p.metrics
        info = self.clip_info(self.cur)
        anchor = self.anchor
        ex, ey = self._root_xy()
        P = np.asarray(p.traj["p"], float)
        seg = float(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])).sum()) if len(P) > 1 else 0.0
        self.path_m += seg
        row = dict(index=int(self.cur), clip=info["clip"], family=info["family"],
                   full=bool(m["full"]), strict=bool(m["task_success"]),
                   drot=round(float(m["drot"]), 3), ori_end=round(float(m["ori_end"]), 3),
                   z_max=round(float(m["z_max"]), 4), xy_end=round(float(m["xy_end"]), 4),
                   env=round(float(m["pmsm"]["max_pmsm_env"]), 4),
                   anchor_x=round(anchor[0], 4), anchor_y=round(anchor[1], 4),
                   end_x=round(ex, 4), end_y=round(ey, 4),
                   drift_x=round(ex - anchor[0], 4), drift_y=round(ey - anchor[1], 4),
                   path_m=round(seg, 4))
        self.results.append(row)
        self.last_end = (ex, ey)
        n = len(self.results)
        strict = sum(1 for r in self.results if r["strict"])
        full = sum(1 for r in self.results if r["full"])
        if not self.quiet:
            print(f"[any] done #{row['index']} {row['clip']}: full={row['full']} strict={row['strict']} "
                  f"drot={row['drot']} ori_end={row['ori_end']} z_max={row['z_max']} "
                  f"xy_end={row['xy_end']} env={row['env']} | anchor=({row['anchor_x']:+.2f},{row['anchor_y']:+.2f}) "
                  f"end=({row['end_x']:+.2f},{row['end_y']:+.2f}) drift=({row['drift_x']:+.2f},{row['drift_y']:+.2f}) "
                  f"| runs={n} strict={strict}/{n} full={full}/{n} queue={len(self.queue)} "
                  f"loop={'on' if self.loop else 'off'}", flush=True)
        if self.loop:
            self.queue.append(self.cur)
        if self.queue:
            self._start_next()
        else:
            self.active = False
            self.cur = None
            if not self.quiet:
                print(f"[any] sequence done: {n} clips, strict {strict}/{n}, full {full}/{n} | "
                      f"stay at ({ex:+.2f},{ey:+.2f}); travelled {self.path_m:.2f} m — no return to origin", flush=True)

    def busy(self):
        return bool(self.active or self.queue)

    # ---- input handling
    def print_list(self):
        print(f"[any] 官方 AnyMotion 104 动作（编号=1..{self.n}；R2+□△○×L1R1→{ANYMOTION_PAD}）", flush=True)
        for i in range(1, self.n + 1):
            c = self.player.clip_info(i)
            mark = " <-- now" if i == self.cur else (" <-- last" if i == self.last else "")
            print(f"{i:3d}  {c['family']:<10} {c['frames']:>3}f  {c['clip']}{mark}", flush=True)

    def apply_key(self, ch):
        if ch in ("\r", "\n"):
            s = self.buf.strip()
            self.buf = ""
            if s:
                try:
                    self.request(int(s))
                except ValueError:
                    print(f"[any] 输入无效: {s!r}（数字 1-{self.n}+回车；a=全部；? 列表）", flush=True)
            return
        if ch in ("\b", "\x7f"):
            self.buf = self.buf[:-1]
            return
        if ch == "\x1b":
            self.running = False
            return
        if ch.isdigit():
            self.buf += ch
            return
        if ch == " ":
            self.paused = not self.paused
            print(f"[any] {'paused' if self.paused else 'resumed'}", flush=True)
            return
        if ch == "R":
            self.reset_start()
            return
        low = ch.lower()
        if low == "q":
            self.running = False
        elif low == "z":
            self.toggle_loop()
        elif low == "r":
            self.repeat_last()
        elif low == "n":
            self.request(self.next_idx(self.nav_base()))
        elif low == "p":
            self.request(self.next_idx(self.nav_base(), -1))
        elif low == "f":
            self.request(self.next_family(self.nav_base()))
        elif low == "a":
            self.enqueue_all()
        elif low == "s":
            self.stop(clear=True, reason="key")
        elif low == "?":
            self.print_list()

    def handle_action(self, act):
        if act in ("any1", "any2", "any3", "any4", "any5", "any6"):
            self.request(ANYMOTION_PAD[int(act[-1]) - 1])
        elif act == "any_prev":
            self.request(self.next_idx(self.nav_base(), -1))
        elif act == "any_next":
            self.request(self.next_idx(self.nav_base()))
        elif act == "any_fam_prev":
            self.request(self.next_family(self.nav_base(), -1))
        elif act == "any_fam_next":
            self.request(self.next_family(self.nav_base()))
        elif act in ("any_repeat", "repeat_mimic"):
            self.repeat_last()
        elif act == "any_list":
            self.print_list()
        elif act == "any_loop":
            self.toggle_loop()
        elif act in ("stop", "passive"):
            self.stop(clear=True, reason="pad")
        elif act == "reset":
            self.reset_start()
        # other FSM actions (walk/flip/getup/...) are ignored in this AnyMotion-only script

    # ---- runners
    def run_headless(self, duration=0.0):
        while self.busy():
            if duration and self.sim_time >= duration:
                print(f"[any] duration {duration:.1f}s reached (sim {self.sim_time:.1f}s)", flush=True)
                break
            self.tick_frame()
        if self.active:
            self.stop(clear=True, reason="duration")

    def run_viewer(self, tty=True, gamepad=True, gamepad_dev="", gamepad_debug=False):
        import mujoco.viewer as mview
        from gamepad import Gamepad

        def key_cb(key):
            try:
                if 65 <= key <= 90:            # GLFW letters -> lowercase (viewer can't do R reset)
                    ch = chr(key + 32)
                else:
                    ch = chr(key)
                self.apply_key(ch)
            except Exception:
                pass

        stop_evt = threading.Event()

        def stdin_loop():
            try:
                import termios
                import tty as _tty
                fd = sys.stdin.fileno()
                old = termios.tcgetattr(fd)
                try:
                    _tty.setcbreak(fd)
                    import select as _select
                    while not stop_evt.is_set():
                        r, _, _ = _select.select([sys.stdin], [], [], 0.1)
                        if r:
                            ch = sys.stdin.read(1)
                            if ch:
                                self.apply_key(ch)
                finally:
                    termios.tcsetattr(fd, termios.TCSADRAIN, old)
            except Exception:
                pass

        if tty and sys.stdin.isatty():
            threading.Thread(target=stdin_loop, daemon=True).start()

        gp = None
        if gamepad:
            gp = Gamepad(dev=gamepad_dev or None, debug=gamepad_debug, verbose=False)
            gp.start()
            time.sleep(0.2)
            print(f"[any] gamepad: {gp.status()}（R2+□△○×L1R1 直选；R2+方向键 上一下一/家族；R2+R3 重放；L2+R3 循环；X/PS/Select 停；Start 复位）", flush=True)

        try:
            w = mview.launch_passive(self.m, self.d, key_callback=key_cb)
        except Exception:
            w = mview.launch_passive(self.m, self.d)
        try:
            w.cam.type = self.mj.mjtCamera.mjCAMERA_FREE
            w.cam.distance = 3.4
            w.cam.azimuth = 315.0
            w.cam.elevation = -18.0
        except Exception:
            pass
        try:
            for fl in ("mjVIS_ACTUATOR", "mjVIS_JOINT", "mjVIS_CONTACTFORCE",
                       "mjVIS_TENDON", "mjVIS_RANGEFINDER"):
                if hasattr(self.mj.mjtVisFlag, fl):
                    w.opt.flags[getattr(self.mj.mjtVisFlag, fl)] = 0
        except Exception:
            pass
        print(f"[any] 官方 AnyMotion 104（独立脚本）scene={self.scene_path.name} | 起始锚点 ({self.start[0]:+.2f},{self.start[1]:+.2f}) | "
              f"播完不回起点/位置累积 (anchor=当前 root xy)", flush=True)
        print("[any] keys: 编号+回车=播放/排队 | a=全部排队 | z=循环 r=重放 n/p=上一下一 f=下一家族 | "
              "s=停止并清空(留原地) space=暂停 | R=显式回起点(终端) | ?=列表 q/Esc=退出", flush=True)
        try:
            while w.is_running() and self.running:
                t0 = time.time()
                if gp is not None:
                    for act in gp.take_actions():
                        self.handle_action(act)
                if not self.paused:
                    self.tick_frame()
                try:
                    rx, ry = self._root_xy()
                    w.cam.lookat[:] = [rx, ry, float(self.d.qpos[self.player.rq + 2]) + 0.15]
                except Exception:
                    pass
                w.sync()
                dt = 0.02 - (time.time() - t0)
                if dt > 0:
                    time.sleep(dt)
        finally:
            stop_evt.set()
            if gp is not None:
                gp.stop()
            try:
                w.close()
            except Exception:
                pass

    # ---- reporting
    def summary(self):
        rs = self.results
        if not rs:
            print("[any] no clip played", flush=True)
            return
        n = len(rs)
        strict = sum(1 for r in rs if r["strict"])
        full = sum(1 for r in rs if r["full"])
        final = (rs[-1]["end_x"], rs[-1]["end_y"])
        start = (rs[0]["anchor_x"], rs[0]["anchor_y"])
        print(f"[any] total {n} clips | tracked_to_end={full}/{n} | strict={strict}/{n} | "
              f"start=({start[0]:+.2f},{start[1]:+.2f}) -> final=({final[0]:+.2f},{final[1]:+.2f}) | "
              f"path={self.path_m:.2f} m | anchors={len(self.anchors)} (anchor=previous end; no return-to-origin)", flush=True)

    def write_csv(self, path):
        if not self.results:
            return
        out = Path(path)
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(self.results[0].keys()))
            w.writeheader()
            w.writerows(self.results)
        print(f"[any] wrote {out} ({len(self.results)} rows)", flush=True)

    def compare(self, path):
        rows = {x["clip"]: x for x in csv.DictReader(open(path, encoding="utf-8"))}
        bad = []
        for r in self.results:
            c = rows.get(r["clip"])
            if c is None:
                bad.append((r["clip"], "missing"))
                continue
            exp_full = (c.get("bestpt_full", "").lower() == "true")
            exp_ok = (c.get("bestpt_task_success", "").lower() == "true")
            if exp_full != r["full"] or exp_ok != r["strict"]:
                bad.append((r["clip"], f"exp full={exp_full} strict={exp_ok}; got full={r['full']} strict={r['strict']}"))
        same = len(self.results) - len(bad)
        print(f"[any] compare vs {path}: {same}/{len(self.results)} pass/fail agree"
              + (f"; MISMATCH {bad[:8]}" if bad else ""), flush=True)


def main():
    ap = argparse.ArgumentParser(
        description="AS2-W 官方 AnyMotion 独立脚本（104 动作；长程：播完不回起点、位置累积）")
    ap.add_argument("--all", action="store_true", help="把 104 个动作按编号 1..104 排队")
    ap.add_argument("--clips", default="", help="逗号分隔的编号/clip 名，如 100,2,103 或 Q2Q_jump,2")
    ap.add_argument("--clip", action="append", default=[], help="按名称追加 clip（可多次）")
    ap.add_argument("--cycles", type=int, default=None,
                    help="序列重复轮数（默认 1；--loop 时忽略并无限循环）")
    ap.add_argument("--loop", action="store_true", help="循环（整段队列循环；单动作=重复该动作）")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="按仿真时间停止（秒；0=不限制；headless 无限循环时用于限时长程）")
    ap.add_argument("--start", nargs=2, type=float, default=[0.0, 0.0], metavar=("X", "Y"),
                    help="起始锚点/机器人初始位置（默认 0 0）")
    ap.add_argument("--headless", action="store_true", help="不开窗口（批量/长程复验；需要 --all/--clips/--clip）")
    ap.add_argument("--list", action="store_true", help="列出 104 个动作")
    ap.add_argument("--out", default="", help="写结果 CSV")
    ap.add_argument("--compare", default="", help="与 official_skills.csv 对比 full/strict 一致性")
    ap.add_argument("--scene", default="", help="场景 XML（默认官方 scene.xml，失败回退 scene_323.xml）")
    ap.add_argument("--root", default=str(ROOT), help="项目根目录")
    ap.add_argument("--quiet", action="store_true", help="不打印逐 clip 过程（保留汇总）")
    ap.add_argument("--no-gamepad", action="store_true", help="不读手柄")
    ap.add_argument("--gamepad-dev", default="", help="指定手柄设备路径（默认自动识别 DualSense）")
    ap.add_argument("--gamepad-debug", action="store_true")
    a = ap.parse_args()

    root = Path(a.root).resolve()
    if a.list:
        # 仅需元数据也可加载；用轻量方式直接列
        meta = load_meta(root)
        fams = {}
        for i, n in enumerate(meta["clips"].keys(), 1):
            c = meta["clips"][n]
            fams.setdefault(c.get("family", "?"), []).append(i)
            print(f"{i:3d}  {c.get('family', '?'):<10} {c.get('frames', 0):>3}f  {n}")
        print(f"[any] total {len(meta['clips'])} clips | families: "
              + ", ".join(f"{k}={len(v)}" for k, v in fams.items()), flush=True)
        print(f"[any] R2+□△○×L1R1 -> {ANYMOTION_PAD}", flush=True)
        return

    s = AnyMotionSession(root=root, scene=a.scene, start=tuple(a.start), quiet=a.quiet)
    seq = []
    if a.all:
        seq += list(range(1, s.n + 1))
    if a.clips:
        seq += parse_clip_list(a.clips, s.clips)
    for nm in a.clip:
        if nm in s.clips:
            seq.append(s.clips.index(nm) + 1)
        elif nm.isdigit():
            seq.append(int(nm))
        else:
            raise SystemExit(f"[any] 无法识别的 clip: {nm!r}")
    for i in seq:
        if not (1 <= i <= s.n):
            raise SystemExit(f"[any] 编号超出范围 1..{s.n}: {i}")

    viewer = (not a.headless) and bool(os.environ.get("DISPLAY"))
    if not viewer and not a.headless:
        print("[any] 无 DISPLAY，自动改为 --headless", flush=True)
    if not viewer and not seq:
        ap.error("headless 需要 --all / --clips / --clip 之一（或 --list）")

    # Long-horizon queue setup:
    #   --loop : preload sequence once; each finished clip is re-appended to the tail
    #            -> a full 104 queue cycles 1..104 endlessly; a single clip repeats itself.
    #   else   : preload sequence * --cycles (default 1), finite.
    if seq:
        if a.loop:
            s.queue = list(seq)
            s.loop = True
        else:
            cycles = 1 if a.cycles is None else max(1, int(a.cycles))
            s.queue = list(seq) * cycles
            if a.cycles is not None and a.cycles < 1:
                print("[any] --cycles <1 按 1 处理", flush=True)
        if viewer and not a.quiet:
            print(f"[any] preloaded {len(s.queue)} clip(s)  loop={'on' if s.loop else 'off'}", flush=True)

    if viewer:
        s.run_viewer(tty=True, gamepad=not a.no_gamepad, gamepad_dev=a.gamepad_dev,
                     gamepad_debug=a.gamepad_debug)
        s.summary()
        if a.compare:
            s.compare(a.compare)
        if a.out:
            s.write_csv(a.out)
        sys.stdout.flush()
        # passive-viewer teardown can segfault on this box; everything is printed/flushed.
        os._exit(0)
    else:
        s.run_headless(duration=a.duration)
        s.summary()
        if a.compare:
            s.compare(a.compare)
        if a.out:
            s.write_csv(a.out)


if __name__ == "__main__":
    main()
