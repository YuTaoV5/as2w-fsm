"""DualSense evdev input for the single MuJoCo viewer. SIM_ONLY.

L1/R1 change lane, D-pad up cycles weights (L2 reverses), L3 cycles cameras.
Hold R2, browse with arrows, then pull L2. R2+R3 opens the picker. There R2 modifies the D-pad, shortcuts and play buttons.
Start returns from AnyMotion. No legacy flip bindings are used.
"""

import glob
import os
import select
import struct
import threading
import time

class Gamepad:
    NAME_HINTS = ("dualsense", "sony", "playstation", "xbox", "gamepad",
                  "joystick", "8bitdo", "pad")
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
    AM_HAT = {(-1, 0): "am_prev", (1, 0): "am_next",
              (0, -1): "am_family_prev", (0, 1): "am_family_next"}
    AM_BUTTON = {"square": "AM/100", "triangle": "AM/82", "circle": "AM/70",
                 "l1": "AM/103", "r1": "AM/94", "r3": "am_play", "l3": "am_preview"}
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
        self.motion = False
        self._neutral_required = False
        self._l2_ready = False
        self._repeat_at = None
        self._stop = threading.Event()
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
        self._stop.set()
        if self._thread is not None:
            self._thread.join()

    def _sync_axes(self, fd):
        # evdev only reports changes. Sample buttons' modifiers on open/reconnect.
        axes = {}
        for code in (0, 1, 2, 3, 4, 5, 16, 17):
            try:
                axes[code] = struct.unpack_from("<i", self._ioctl(fd, 0x80184540 + code, bytes(24)))[0]
            except OSError:
                continue
        with self.lock:
            self.axes = axes
            self.hat = (axes.get(self.AX_HATX, 0), axes.get(self.AX_HATY, 0))
            self.r2 = axes.get(self.AX_RZ, 0) > 180
            self._rearm()

    def _rearm(self):
        self.actions.clear()
        self._l2_ready = self.r2 and self.axes.get(self.AX_Z, 0) <= 25
        self._repeat_at = None
        self._neutral_required = True

    def set_motion(self, active):
        """Keep one live evdev stream. Drop queued inputs when switching the motion menu."""
        with self.lock:
            self.motion = active
            self._rearm()

    def _open(self):
        found = self._find()
        if not found:
            return False
        path, name = found
        try:
            fd = os.open(path, os.O_RDONLY | getattr(os, "O_NONBLOCK", 0))
        except OSError:
            return False
        self._sync_axes(fd)
        self.fd, self.path, self.name = fd, path, name
        self._open_events += 1
        if self.verbose:
            print(f"[pad] {name} @ {path}", flush=True)
        return True

    def _run(self):
        try:
            self._read_events()
        finally:
            if self.fd is not None:
                os.close(self.fd)
                self.fd = None

    def _read_events(self):
        fmt = struct.Struct("<qqHHi")
        dropped = False
        while not self._stop.is_set():
            if self.fd is None:
                if not self._open():
                    self._stop.wait(1.5)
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
                dropped = False
                self._pending.clear()
                with self.lock:
                    self.axes.clear()
                    self.hat = (0, 0)
                    self.r2 = False
                    self._rearm()
                    self.actions.append("stop")
                if self.debug:
                    print("[pad] device lost, retrying", flush=True)
                self._stop.wait(0.5)
                continue
            for off in range(0, len(data) - 23, 24):
                _s, _us, typ, code, val = fmt.unpack_from(data, off)
                if self.debug:
                    print(f"[pad:raw] type={typ} code={code:#x} value={val}", flush=True)
                if typ == 0 and code == 3:  # SYN_DROPPED
                    dropped = True
                    self._pending.clear()
                    with self.lock:
                        self.axes.clear()
                        self.r2 = False
                        self._rearm()
                        self.actions.append("stop")
                elif typ == 0 and code == 0:  # SYN_REPORT
                    if dropped:
                        self._sync_axes(self.fd)
                        dropped = False
                    elif self._pending:
                        self._process_events(self._pending)
                    self._pending.clear()
                elif not dropped and typ in (self.EV_ABS, self.EV_KEY):
                    self._pending.append((typ, code, val))

    def _process_events(self, events):
        """Decode a whole USB report before interpreting a chord."""
        with self.lock:
            self.axes.update({c: v for t, c, v in events if t == self.EV_ABS})
            pressed = [self.BTN_NAMES[c] for t, c, v in events
                       if t == self.EV_KEY and v == 1 and c in self.BTN_NAMES]
            previous = self.r2
            trigger = self.axes.get(self.AX_RZ, 0)
            self.r2 = trigger > (120 if previous else 180)
            left = self.axes.get(self.AX_Z, 0)
            play = previous and self.r2 and self._l2_ready and left > 180
            if not self.r2 or left > 180:
                self._l2_ready = False
            elif left <= 25:
                self._l2_ready = True
            old = self.hat
            self.hat = (self.axes.get(self.AX_HATX, 0), self.axes.get(self.AX_HATY, 0))
            if self.hat != old or pressed or not self.r2:
                self._repeat_at = None
            for key in ("select", "start", "ps", "cross"):
                if key in pressed:
                    self._rearm()
                    self.actions.append("return" if self.motion and key == "start" else self.BTN_ACTION[key])
                    return
            if not self.r2 and (trigger > 0 or previous):
                return  # ambiguous partial trigger/release: never leak into base layer
            if self.r2 and not self.motion and pressed:
                if "r3" in pressed:
                    self.actions.append("anymotion")
                return
            if self.hat != old and old == (0, 0):
                act = (self.AM_HAT if self.r2 else self.DPAD_ACTION).get(self.hat)
                if act == "w3_toggle" and left > 180:
                    act = "weight_prev"
                if act:
                    self.actions.append(act)
                    if act in ("am_prev", "am_next"):
                        self._repeat_at = time.monotonic() + 0.45
            if play and not pressed:
                self.actions.append("am_play")
            mapping = self.AM_BUTTON if self.r2 else self.BTN_ACTION
            for key in pressed:
                act = mapping.get(key)
                if act:
                    self.actions.append(act)

    def take_actions(self):
        with self.lock:
            if self._repeat_at is not None and time.monotonic() >= self._repeat_at:
                self.actions.append(self.AM_HAT[self.hat])
                self._repeat_at = time.monotonic() + 0.14
            out, self.actions = self.actions, []
        if out and self.verbose:
            print("[pad] " + " ".join(out), flush=True)
        return out

    def command(self):
        """Ignore stale deflections on hot-plug, mode return and explicit stop."""
        with self.lock:
            ax = dict(self.axes)
            if self.motion or self.r2 or ax.get(self.AX_RZ, 0) > 0:
                return None
            if self._neutral_required:
                if any(abs(ax.get(c, mid) - mid) >= self.DEADZONE * 127
                       for c, mid in ((self.AX_X, 128), (self.AX_Y, 127), (self.AX_RX, 128))):
                    return None
                self._neutral_required = False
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
