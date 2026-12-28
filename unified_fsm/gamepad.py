"""AS2-W 手柄读取（Linux evdev 纯 Python；新 FSM 的 DualSense 映射）。

统一手柄层（2026-12-28；与 legacy AS2-W 窗口一致；R2 = AnyMotion 保留层）：
  左摇杆 : vx (上下) + vy (左右)，满量程 vx +1.2/−0.8、vy ±0.4
  右摇杆 : wz ±0.8
  L2     : 精细 ×0.4（单独按下；R2 按住时新 FSM 为安全锁定，不缩放/不动作）
  R2     : **AnyMotion/legacy 保留层**。新 FSM 正常窗口按住 R2 = 安全锁定：松杆、忽略所有方向/按键
           （不会再让 R2+←/→ 改 lane、R2+↑ 改权重、R2+L2 变 fine）；**R2+R3 = 切到老 AS2-W AnyMotion 窗口**
           （`./run.sh` 默认内建：新 FSM 窗口关闭→老 AnyMotion 窗口；关闭它自动回新 FSM；也可 `--anymotion-menu`）。
  □ (square)   : 平地合一模型（新窗口 v454；legacy 窗口 v449）
  △ (triangle) : 起身（新窗口 V12 GETUP；legacy 老 S8 GETUP；行走中忽略/按旧 FSM 规则）
  R3           : F160 合一模型（新窗口切换/站定；legacy 老 FSM F160）
  L3           : 切换视角 camera（新窗口；legacy 单按无，R2+L3=AnyMotion 预览）
  ○ (circle)   : FACTORY_STAND 站定
  × (cross)    : 松杆（stick=0；F160 零杆仍前移，停车请按 ○ 或 Select）
  PS           : 松杆 stop（与旧窗口一致；相机改到 L3）
  L1 / R1      : 新窗口 上一/下一 lane；legacy 窗口按 --unified-pad 无动作（避免误触旧侧空翻/后空翻）
  D-pad ← / →  : 新窗口 上一/下一 lane；legacy 按 --unified-pad 无动作（R2+←/→ = AnyMotion 上/下一动作）
  D-pad ↑      : 新窗口 循环权重（7 档）；legacy 无动作（R2+↑/↓ = AnyMotion 上一/下一家族）
  D-pad ↓      : 新窗口 spawn lane；legacy 无动作
  Select       : PASSIVE         Start : 重置当前 lane (READY)
  legacy 窗口 R2 层：R2+←/→ 选动作、R2+↑/↓ 选家族、R2+L2（先按住R2再扣L2）或 R2+R3 播放、R2+L3 预览、
                    R2+□100 △82 ○70 L1 103 R1 94 直选；单按 R3=F160、△=getup。
"""

import glob
import os
import select
import struct
import threading
import time

class Gamepad:
    """PS5 DualSense / 通用 evdev 手柄读取（新 FSM；R2 = AnyMotion 保留层 / 安全锁定）。

    Mapping (unified; DualSense names, Xbox in brackets):
      left stick : vx (up/down) + vy (left/right); full = vx +1.2/-0.8, vy +-0.4
      right stick: wz (left/right), full = +-0.8; L2 alone = fine x0.4
      square [X]    : v454 平地合一模型
      triangle [Y]  : getup (V12; READY/PASSIVE/FACTORY_STAND only; ignored while walking)
      R3             : F160 合一模型 (toggle; F160WALK -> FACTORY_STAND, else -> F160WALK)
      L3             : camera toggle (view chase/free)
      circle [B]    : FACTORY_STAND
      cross [A]     : zero stick (NOT a brake for F160)
      PS            : stop (zero stick; same as legacy window)
      L1 / R1       : prev / next lane (reset -> READY)
      D-pad left/right : prev / next lane; up = cycle 7 weights; down = spawn lane
      Select        : PASSIVE     Start : reset current lane (READY)
      R2            : RESERVED AnyMotion/legacy layer. In normal new-FSM window holding R2 is a
                      SAFE LOCK: sticks neutral + all D-pad/buttons ignored + L2 fine ignored,
                      so R2+arrows cannot change lane/weight and R2+L2 cannot act as fine/confirm.
                      **R2+R3 = switch to old AS2-W AnyMotion window** (default ./run.sh built-in;
                      close that window to return to new FSM; or --anymotion-menu/--legacy-as2w).
    """

    NAME_HINTS = ("dualsense", "sony", "playstation", "xbox", "gamepad",
                  "joystick", "8bitdo", "pad")
    # NOTE: intentionally NO "l3"/"r3" entries -> stick-click buttons are ignored; the F160
    # unified model is switched with triangle (0x133, Xbox Y), so pads without R3 work.
    BTN = {
        "cross": 0x130, "circle": 0x131, "triangle": 0x133, "square": 0x134,
        "l1": 0x136, "r1": 0x137, "select": 0x13a, "start": 0x13b, "ps": 0x13c,
        "l3": 0x13d, "r3": 0x13e,
    }
    BTN_NAMES = {v: k for k, v in BTN.items()}
    BTN_ACTION = {
        "cross": "stop", "circle": "stand", "triangle": "getup",
        "square": "v454", "l1": "lane_prev", "r1": "lane_next",
        "select": "passive", "start": "reset", "ps": "stop",
        "l3": "camera", "r3": "f160",
    }
    DPAD_ACTION = {(-1, 0): "lane_prev", (1, 0): "lane_next", (0, -1): "w3_toggle", (0, 1): "spawn"}
    AX_X, AX_Y, AX_Z, AX_RX, AX_RY, AX_RZ = 0, 1, 2, 3, 4, 5
    AX_HATX, AX_HATY = 16, 17
    EV_KEY, EV_ABS = 1, 3
    DEADZONE = 0.12
    # full-deflection command = v398 capability (no extra cap):
    # forward vx 1.2, reverse -0.8, vy +-0.4, wz +-0.8; L2 = fine x0.4
    ENVELOPE = (1.20, 0.40, 0.80)
    ENVELOPE_REV = (0.80, 0.40, 0.80)
    FINE = 0.4

    def __init__(self, dev=None, debug=False, verbose=True):
        self.dev = dev or None
        self.debug = debug
        self.verbose = verbose
        self.fd = None
        self.path = None
        self.name = ""
        self.lock = threading.Lock()
        self.axes = {}
        self.hat = (0, 0)
        self.actions = []
        self.r2 = False              # AnyMotion/legacy reserved layer; safe-lock in new FSM
        self._pending = []           # EV_KEY/EV_ABS events until SYN_REPORT (R2 order-proof)
        self._paused = False         # pause while old AS2-W AnyMotion child window owns the pad
        self._stop = False
        self._thread = None
        self._open_events = 0

    # ---- ioctl helpers ---------------------------------------------------
    @staticmethod
    def _ioctl(fd, req, buf):
        import fcntl
        return fcntl.ioctl(fd, req, buf)

    def _probe(self, path):
        """Return (name, cap_ok, name_ok) or None."""
        try:
            fd = os.open(path, os.O_RDONLY | getattr(os, "O_NONBLOCK", 0))
        except OSError:
            return None
        try:
            name = self._ioctl(fd, 0x81004506, b"\0" * 256).split(b"\0")[0].decode("utf-8", "replace")
            kb = self._ioctl(fd, 0x80604521, b"\0" * 96)   # EVIOCGBIT(EV_KEY, 96)
            ab = self._ioctl(fd, 0x80084523, b"\0" * 8)    # EVIOCGBIT(EV_ABS, 8)
            has = lambda bits, i: bool(bits[i // 8] >> (i % 8) & 1)
            cap_ok = (has(ab, self.AX_X) and has(ab, self.AX_RX)
                      and has(kb, 0x130) and has(ab, self.AX_HATX))
            name_ok = any(h in name.lower() for h in self.NAME_HINTS)
            return name, cap_ok, name_ok
        except Exception:
            return None
        finally:
            try:
                os.close(fd)
            except OSError:
                pass

    def _find(self):
        if self.dev:
            r = self._probe(self.dev)
            return (self.dev, r[0]) if r else None
        cands = []
        for path in sorted(glob.glob("/dev/input/event*")):
            r = self._probe(path)
            if r and r[1]:
                cands.append((2 if r[2] else 0, path, r[0]))
        if not cands:
            return None
        cands.sort(key=lambda x: -x[0])
        return cands[0][1], cands[0][2]

    # ---- thread ----------------------------------------------------------
    def start(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, daemon=True)
            self._thread.start()

    def stop(self):
        self._stop = True

    def _open(self):
        found = self._find()
        if not found:
            return False
        path, name = found
        try:
            fd = os.open(path, os.O_RDONLY | getattr(os, "O_NONBLOCK", 0))
        except OSError:
            return False
        self.fd, self.path, self.name = fd, path, name
        self._open_events += 1
        if self.verbose:
            print(f"[pad] {name} @ {path}", flush=True)
            print("[pad] LX/LY=move(vx +1.2/-0.8, vy ±0.4) RX=turn(wz ±0.8) L2=fine(x0.4) | "
                  "□=v454  △=getup(V12)  R3=F160(切换/站定)  ○=站定  ×=松杆  PS=stop  L3=视角 | "
                  "L1/R1 / D-pad←→=lane  D-pad↑=权重7档循环  D-pad↓=spawn | Select=passive Start=重置 | "
                  "R2=AnyMotion保留层/新窗口安全锁定(按住=松杆且忽略所有方向/按键)；R2+R3 或键盘 F → 老 AS2-W AnyMotion 窗口（关闭后回新 FSM）", flush=True)
        return True

    def _run(self):
        fmt = struct.Struct("<qqHHi")     # Linux 64-bit struct input_event (24 B)
        while not self._stop:
            if self._paused:
                time.sleep(0.05)
                continue
            if self.fd is None:
                if not self._open():
                    time.sleep(1.5)
                    continue
            try:
                r, _, _ = select.select([self.fd], [], [], 0.1)
                if not r:
                    continue
                data = os.read(self.fd, 24 * 64)
            except OSError:
                data = b""
            if not data:
                try:
                    os.close(self.fd)
                except OSError:
                    pass
                self.fd = None
                if self.debug:
                    print("[pad] device lost, retrying", flush=True)
                time.sleep(0.5)
                continue
            for off in range(0, len(data) - 23, 24):
                _s, _us, typ, code, val = fmt.unpack_from(data, off)
                if self.debug:
                    print(f"[pad:raw] type={typ} code={code:#x} value={val}", flush=True)
                if typ == 0 and code == 0:          # SYN_REPORT: decode whole packet (R2/button order-proof)
                    if self._pending:
                        self._process_events(self._pending); self._pending = []
                elif typ == 0 and code == 3:        # SYN_DROPPED: resync
                    self._pending.clear()
                    with self.lock:
                        self.axes.clear(); self.r2 = False; self.hat = (0, 0)
                elif typ in (self.EV_ABS, self.EV_KEY):
                    self._pending.append((typ, code, val))

    def _process_events(self, events):
        """Apply one SYN_REPORT packet: axes first, then buttons/hat; R2 held => safe lock (suppress all)."""
        with self.lock:
            for t, c, v in events:
                if t == self.EV_ABS:
                    self.axes[c] = v
            was_r2 = self.r2
            self.r2 = float(self.axes.get(self.AX_RZ, 0)) > 180
            r2 = self.r2
            nx = int(self.axes.get(self.AX_HATX, 0)); ny = int(self.axes.get(self.AX_HATY, 0))
            hat_changed = (nx, ny) != self.hat
            self.hat = (nx, ny)
        if r2 and not was_r2 and self.verbose:
            print("[pad] R2 保留为 AnyMotion/legacy 层：新 FSM 正常窗口按住 R2 = 安全锁定（松杆；R2+方向/按键不改 lane/权重/模型，也不触发动作）；R2+R3 → 老 AS2-W AnyMotion 窗口（或 F 键；关闭后回新 FSM）", flush=True)
        if r2:
            for t, c, v in events:
                if t == self.EV_KEY and v == 1 and c == self.BTN["r3"]:
                    with self.lock:
                        self.actions.append("anymotion")
                    if self.verbose:
                        print("[pad] R2+R3 -> anymotion (switch to legacy AS2-W AnyMotion window)", flush=True)
            return
        if hat_changed:
            self._emit("d-pad", self.DPAD_ACTION.get((nx, ny)))
        for t, c, v in events:
            if t == self.EV_KEY and v == 1:
                nm = self.BTN_NAMES.get(c)
                if nm:
                    self._emit(nm, self.BTN_ACTION.get(nm))

    def _emit(self, src, act):
        if not act or self.r2:
            return
        with self.lock:
            self.actions.append(act)
        if self.verbose:
            print(f"[pad] {src} -> {act}", flush=True)

    # ---- state for the main loop ----------------------------------------
    def pause(self):
        """Pause reading & clear state while old AS2-W AnyMotion child owns the gamepad."""
        self._paused = True
        with self.lock:
            self.actions = []; self._pending = []; self.axes.clear(); self.hat = (0, 0); self.r2 = False
        try:
            if self.fd is not None:
                while True:
                    d = os.read(self.fd, 24 * 64)
                    if not d:
                        break
        except Exception:
            pass

    def resume(self):
        """Drain events generated during pause, clear stale state, resume reading."""
        try:
            if self.fd is not None:
                while True:
                    d = os.read(self.fd, 24 * 64)
                    if not d:
                        break
        except Exception:
            pass
        with self.lock:
            self.actions = []; self._pending = []; self.axes.clear(); self.hat = (0, 0); self.r2 = False
        self._paused = False

    def take_actions(self):
        with self.lock:
            if self._paused:
                self.actions = []
                return []
            out, self.actions = self.actions, []
        return out

    def command(self):
        """Current stick/trigger command (vx, vy, wz) or None when centered."""
        if self._paused:
            return None
        with self.lock:
            ax = dict(self.axes)
            r2 = self.r2
        if r2:
            return None                 # R2 reserved AnyMotion layer: safe lock in new FSM
        env = self.ENVELOPE

        def stick(code, center):
            if code not in ax:
                return 0.0
            v = (float(ax[code]) - center) / 127.0
            v = max(-1.0, min(1.0, v))
            if abs(v) < self.DEADZONE:
                return 0.0
            return float((abs(v) - self.DEADZONE) / (1.0 - self.DEADZONE) * (1 if v > 0 else -1))

        ly = stick(self.AX_Y, 127)          # up = raw<127 -> negative
        lx = stick(self.AX_X, 128)          # right = positive
        rx = stick(self.AX_RX, 128)
        fwd = -ly
        vx = (env[0] if fwd >= 0 else self.ENVELOPE_REV[0]) * fwd
        vy = env[1] * (-lx)
        wz = env[2] * (-rx)
        l2 = float(ax.get(self.AX_Z, 0)) / 255.0
        if l2 > 0.3 and not r2:
            vx, vy, wz = vx * self.FINE, vy * self.FINE, wz * self.FINE
        if abs(vx) < 0.02 and abs(vy) < 0.02 and abs(wz) < 0.02:
            return None
        return (vx, vy, wz)

    def connected(self):
        return self.fd is not None

    def status(self):
        return "ok" if self.connected() else "no device"
