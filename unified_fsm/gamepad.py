"""AS2-W 手柄读取（Linux evdev 纯 Python；从老 FSM 的 Gamepad 拆出，映射改为新合一模型 FSM）。

新 FSM 手柄映射（无 R3！）：
  左摇杆 : vx (上下) + vy (左右)，满量程 vx +1.2/−0.8、vy ±0.4（v449 用；F160 只取 vx≥0→×0.45）
  右摇杆 : wz ±0.8（v449 用；F160 不送 wz）
  L2     : 精细 ×0.4
  □ (square)   : v454 合一模型（默认；READY 开始 / F160WALK 中切回 / FLATWALK 无操作）
  △ (triangle) : F160 合一模型（READY 开始 / FLATWALK 中切入 / F160WALK 中→站定）
  ○ (circle)   : FACTORY_STAND 站定
  × (cross)    : 松杆（stick=0；v449 保持/刹停，F160 零杆仍前移 → 停车请按 ○ 或 Select）
  L1 / R1      : 上一个 / 下一个 lane（重置到该 lane 起点 → READY）
  D-pad ← / →  : 上一个 / 下一个 lane；D-pad ↑ = 切换 W3 权重 (w3L_2000 ↔ w3L_3500)；D-pad ↓ = spawn（重置用 Start / 键盘 R）
  Select       : PASSIVE         Start : 重置当前 lane (READY)      PS : 切换视角
  R3 / L3 / R2 : 不使用（本 FSM 不依赖 R3；没有 R3 的手柄也能用 △ 切 F160）
"""

import glob
import os
import select
import struct
import threading
import time

class Gamepad:
    """PS5 DualSense / 通用 evdev 手柄读取（新合一模型 FSM；不使用 R3）。

    Mapping (new unified FSM; Xbox names in brackets):
      left stick : vx (up/down) + vy (left/right); full = vx +1.2/-0.8, vy +-0.4
      right stick: wz (left/right), full = +-0.8; L2 = fine x0.4
      square [X]    : v454 合一模型 (FLATWALK; default)
      triangle [Y]  : F160 合一模型 (F160WALK; toggles to stand if already F160WALK)
      circle [B]    : FACTORY_STAND
      cross [A]     : zero stick (NOT a brake for F160)
      L1 / R1       : prev / next lane (reset -> READY)
      D-pad left/right : prev / next lane; up = reset current lane; down = spawn lane
      Select        : PASSIVE     Start : reset current lane (READY)     PS : toggle camera (chase/free)
      R3 / L3 / R2  : unused (F160 switch is triangle -> no R3 needed)
    """

    NAME_HINTS = ("dualsense", "sony", "playstation", "xbox", "gamepad",
                  "joystick", "8bitdo", "pad")
    # NOTE: intentionally NO "l3"/"r3" entries -> stick-click buttons are ignored; the F160
    # unified model is switched with triangle (0x133, Xbox Y), so pads without R3 work.
    BTN = {
        "cross": 0x130, "circle": 0x131, "triangle": 0x133, "square": 0x134,
        "l1": 0x136, "r1": 0x137, "select": 0x13a, "start": 0x13b, "ps": 0x13c,
    }
    BTN_NAMES = {v: k for k, v in BTN.items()}
    BTN_ACTION = {
        "cross": "stop", "circle": "stand", "triangle": "f160",
        "square": "v454", "l1": "lane_prev", "r1": "lane_next",
        "select": "passive", "start": "reset", "ps": "camera",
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
                  "□=v454  △=F160(切换/站定)  ○=站定  ×=松杆 | L1/R1=上一/下一 lane  D-pad ←→=lane ↑=切换W3权重 ↓=spawn | "
                  "Select=passive Start=重置 PS=切换视角 | R3/L3/R2 不用(无R3手柄可用△)", flush=True)
        return True

    def _run(self):
        fmt = struct.Struct("<qqHHi")     # Linux 64-bit struct input_event (24 B)
        while not self._stop:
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
                if typ == self.EV_ABS:
                    with self.lock:
                        self.axes[code] = val
                    if code in (self.AX_HATX, self.AX_HATY):
                        self._hat_event()
                elif typ == self.EV_KEY:
                    nm = self.BTN_NAMES.get(code)
                    if nm and val == 1:
                        self._emit(nm, self.BTN_ACTION.get(nm))

    def _hat_event(self):
        with self.lock:
            nx = int(self.axes.get(self.AX_HATX, 0))
            ny = int(self.axes.get(self.AX_HATY, 0))
            if (nx, ny) == self.hat:
                return
            self.hat = (nx, ny)
        act = self.DPAD_ACTION.get((nx, ny))
        if act:
            self._emit("d-pad", act)

    def _emit(self, src, act):
        if not act:
            return
        with self.lock:
            self.actions.append(act)
        if self.verbose:
            print(f"[pad] {src} -> {act}", flush=True)

    # ---- state for the main loop ----------------------------------------
    def take_actions(self):
        with self.lock:
            out, self.actions = self.actions, []
        return out

    def command(self):
        """Current stick/trigger command (vx, vy, wz) or None when centered."""
        with self.lock:
            ax = dict(self.axes)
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
        if l2 > 0.3:
            vx, vy, wz = vx * self.FINE, vy * self.FINE, wz * self.FINE
        if abs(vx) < 0.02 and abs(vy) < 0.02 and abs(wz) < 0.02:
            return None
        return (vx, vy, wz)

    def connected(self):
        return self.fd is not None

    def status(self):
        return "ok" if self.connected() else "no device"
