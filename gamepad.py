"""AS2-W 手柄读取（Linux evdev 纯 Python；anymotion.py 使用）。

从原 FSM 的 Gamepad 类提取（2026-12-16 拆分脚本）：自动识别 DualSense / 通用 evdev 手柄，
R2/L2 组合键映射为 any* 动作（AnyMotion 直选/上一下一/家族/重放/列表/循环）。
本模块只管读设备并产出动作名；动作含义由 anymotion.py 解释。
"""
from __future__ import annotations

import glob
import os
import select
import struct
import threading
import time

class Gamepad:
    """PS5 DualSense (or generic evdev pad) reader.

    Reads /dev/input/event* directly.  Auto-detects the Sony DualSense
    (ABS_X/ABS_RX + BTN_SOUTH, name hint) or uses --gamepad-dev PATH.

    Mapping (DualSense):
      left stick   : vx (up/down) + vy (left/right), proportional
      right stick  : wz (left/right), proportional
      full stick   = v398 capability: vx +1.2 (fwd) / -0.8 (rev), vy +-0.4, wz +-0.8
      L2 (fine)    : all axes x0.4;  L2+R3 = AnyMotion loop on/off;  L2+L3 = list
      R2 (combos)  : R2+square/triangle/circle/cross/l1/r1 = AnyMotion direct;
                     R2+left/right = prev/next; R2+up/down = family prev/next;
                     R2+R3 = repeat last; R2+L3 = list
      Cross (X)    : stop (zero command)      Circle (O)  : FACTORY_STAND
      Triangle     : GETUP                    Square ([]) : FLATWALK
      L1           : SIDEFLIP (侧空翻)         R1          : BACKFLIP (后空翻)
      R3           : replay last AnyMotion (queued while a clip plays)
      L3           : AnyMotion list
      D-pad        : up=jump down=sit left=twist right=shake
      Select       : PASSIVE (motion off)     Start       : reset (R)
      PS           : stop
    """

    NAME_HINTS = ("dualsense", "sony", "playstation", "xbox", "gamepad",
                  "joystick", "8bitdo", "pad")
    BTN = {
        "cross": 0x130, "circle": 0x131, "triangle": 0x133, "square": 0x134,
        "l1": 0x136, "r1": 0x137, "select": 0x13a, "start": 0x13b,
        "ps": 0x13c, "l3": 0x13d, "r3": 0x13e,
    }
    BTN_NAMES = {v: k for k, v in BTN.items()}
    BTN_ACTION = {
        "cross": "stop", "circle": "stand", "triangle": "getup",
        "square": "walk", "l1": "sideflip", "r1": "backflip",
        "select": "passive", "start": "reset", "ps": "stop",
        "r3": "repeat_mimic",          # replay last AnyMotion clip
        "l3": "any_list",              # print AnyMotion list
    }
    DPAD_ACTION = {(0, -1): "jump", (0, 1): "sit", (-1, 0): "twist", (1, 0): "shake"}
    # ---- combo modifiers (2026-12-16): hold R2 = AnyMotion (direct / prev-next / family /
    # repeat / list); hold L2 + R3 = loop toggle, L2 + L3 = list (L2 alone = fine speed).
    COMBO_BTN_L2 = {"r3": "any_loop", "l3": "any_list"}
    COMBO_BTN_R2 = {"square": "any1", "triangle": "any2", "circle": "any3",
                    "cross": "any4", "l1": "any5", "r1": "any6",
                    "l3": "any_list", "r3": "any_repeat"}
    COMBO_DPAD_R2 = {(-1, 0): "any_prev", (1, 0): "any_next",
                     (0, -1): "any_fam_prev", (0, 1): "any_fam_next"}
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
            print("[pad] LX/LY=move(vx +1.2/-0.8, vy ±0.4)  RX=turn(wz ±0.8)  L2=fine(x0.4) | X=stop  O=stand  "
                  "△=getup  □=walk | L1=sideflip  R1=backflip | "
                  "D-pad: ↑jump ↓sit ←twist →shake | Select=passive  Start=reset  PS=stop | R3=重放上次 | L3=列表 | R2+□△○×L1R1=AnyMotion直选, R2+←→=上一个/下一个, R2+↑↓=家族, R2+R3=重放, R2+L3=列表 | L2+R3=循环开关, L2+L3=列表 | L2 only=fine speed",
                  flush=True)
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
                        src, act = self._button_press(nm)
                        self._emit(src, act)

    def _modifier(self):
        """Combo modifier held: 'l2' (loop/list only), 'r2' (AnyMotion) or ''."""
        with self.lock:
            l2 = float(self.axes.get(self.AX_Z, 0)) / 255.0
            r2 = float(self.axes.get(self.AX_RZ, 0)) / 255.0
        if l2 > 0.3:
            return "l2"
        if r2 > 0.3:
            return "r2"
        return ""

    def _button_press(self, nm):
        """(source, action) for a pressed button, honouring L2/R2 combo modifiers."""
        mod = self._modifier()
        if mod == "l2":
            act = self.COMBO_BTN_L2.get(nm)
            if act:
                return ("pad:l2+" + nm, act)
        elif mod == "r2":
            act = self.COMBO_BTN_R2.get(nm)
            if act:
                return ("pad:r2+" + nm, act)
        return (nm, self.BTN_ACTION.get(nm))

    def _hat_action(self, nx, ny):
        """(source, action) for a d-pad position, honouring the R2 combo modifier."""
        if self._modifier() == "r2":
            return ("pad:r2+d-pad", self.COMBO_DPAD_R2.get((nx, ny)))
        return ("d-pad", self.DPAD_ACTION.get((nx, ny)))

    def _hat_event(self):
        with self.lock:
            nx = int(self.axes.get(self.AX_HATX, 0))
            ny = int(self.axes.get(self.AX_HATY, 0))
            if (nx, ny) == self.hat:
                return
            self.hat = (nx, ny)
        src, act = self._hat_action(nx, ny)
        if act:
            self._emit(src, act)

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
