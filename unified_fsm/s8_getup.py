"""AS2-W unified getup S8 (P3 simulation candidate) - Python ctypes wrapper around the delivered C++ core.

Core: getup.hpp from AS2W-unified-getup P3 S8 release (SHA256 2c1b443e479a7722db7ed8ffec05085e5bdbef1a685c3dfa4684e6f476c4eae1).
This module only exposes the controller (50 Hz tick + per-physics-substep torque limiter); the caller must:
  * call tick() once per 20 ms control tick with q/dq (CANON = FL FR RL RR x hip,thigh,calf then FL FR RL RR wheels),
    body gravity (3) and body angular velocity/gyro (3);
  * call torque(j, q, dq) at EVERY physics substep (800 Hz for S8) and apply it as joint torque;
  * run the scene at 1/800 s timestep for GETUP (old as2w_fsm flat scene is already 1.25 ms; unified_fsm switches temporarily).

S8 is a feedback controller; it does NOT load old getup weights or ONNX. S8 is SIM_ONLY (not real-robot cleared).
"""
import ctypes
import os
import subprocess

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_LIB_PATH = os.path.join(_HERE, "libs8.so")
_SRC = os.path.join(_HERE, "s8_capi.cpp")

# S8 joint limits (from getup.hpp; first 12 = legs CANON FL FR RL RR x hip, thigh, calf)
JOINT_LOW = np.array([-0.785, -2.0, -2.7677] * 2 + [-0.785, -1.3, -2.7677] * 2)
JOINT_HIGH = np.array([0.785, 3.492, -0.8133] * 2 + [0.785, 4.19, -0.8133] * 2)

PHASES = ["CAPTURE", "FOLD", "BRACE", "CENTER", "RISE", "CONFIRM", "SOFTEN", "HOLD", "STOP", "ABSORB", "UNTANGLE"]
STOP, HOLD, CONFIRM, SOFTEN = 8, 7, 5, 6


def _ensure_lib():
    if not os.path.isfile(_LIB_PATH) or (os.path.isfile(_SRC) and os.path.getmtime(_SRC) > os.path.getmtime(_LIB_PATH)):
        if not os.path.isfile(_SRC):
            raise RuntimeError("libs8.so missing and s8_capi.cpp not found in " + _HERE)
        subprocess.check_call(["g++", "-O2", "-std=c++17", "-shared", "-fPIC", "-o", _LIB_PATH, _SRC], cwd=_HERE)
    return ctypes.CDLL(_LIB_PATH)


class S8Getup:
    """Thin wrapper around the delivered C++ S8 unified-getup controller."""

    def __init__(self, hip=0.15):
        self._lib = _ensure_lib()
        lib = self._lib
        lib.s8_new.restype = ctypes.c_void_p
        lib.s8_new.argtypes = [ctypes.c_double]
        lib.s8_free.argtypes = [ctypes.c_void_p]
        lib.s8_tick.argtypes = [ctypes.c_void_p] + [ctypes.POINTER(ctypes.c_double)] * 5 + \
                              [ctypes.POINTER(ctypes.c_double)] * 2 + [ctypes.POINTER(ctypes.c_int)] * 2
        lib.s8_torque.restype = ctypes.c_double
        lib.s8_torque.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_double, ctypes.c_double]
        self._hip = float(hip)
        self._h = None
        self.target = np.zeros(16)
        self.kp = 200.0
        self.kd = 5.0
        self.phase = 0
        self.retry = 0
        self.reset()

    def reset(self):
        if self._h:
            self._lib.s8_free(self._h)
        self._h = self._lib.s8_new(self._hip)
        self.target[:] = 0.0
        self.kp, self.kd, self.phase, self.retry = 200.0, 5.0, 0, 0

    def __del__(self):
        try:
            if getattr(self, "_h", None):
                self._lib.s8_free(self._h)
                self._h = None
        except Exception:
            pass

    def close(self):
        self.__del__()

    def tick(self, q, dq, gravity, gyro):
        q = np.ascontiguousarray(q, dtype=np.float64)
        dq = np.ascontiguousarray(dq, dtype=np.float64)
        g = np.ascontiguousarray(gravity, dtype=np.float64)
        w = np.ascontiguousarray(gyro, dtype=np.float64)
        target = np.zeros(16, dtype=np.float64)
        kp = ctypes.c_double(0.0); kd = ctypes.c_double(0.0); phase = ctypes.c_int(0); retry = ctypes.c_int(0)
        lib = self._lib
        lib.s8_tick(self._h,
                    q.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                    dq.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                    g.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                    w.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                    target.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
                    ctypes.byref(kp), ctypes.byref(kd), ctypes.byref(phase), ctypes.byref(retry))
        self.target = target
        self.kp = float(kp.value); self.kd = float(kd.value)
        self.phase = int(phase.value); self.retry = int(retry.value)
        return dict(target=target.copy(), kp=self.kp, kd=self.kd, phase=self.phase,
                    phase_name=PHASES[self.phase], retry=self.retry)

    def torque(self, j, q, dq):
        return float(self._lib.s8_torque(self._h, int(j), float(q), float(dq)))

    def torques(self, q, dq):
        return np.array([self.torque(j, q[j], dq[j]) for j in range(16)], dtype=np.float64)

    @property
    def phase_name(self):
        return PHASES[self.phase]


def stand_pose(hip=0.15):
    """S8 standard pose, CANON order FL FR RL RR x (hip, thigh, calf), then 4 wheels."""
    p = np.zeros(16)
    for i in range(4):
        p[3 * i] = hip if i % 2 else -hip
        p[3 * i + 1] = 0.60
        p[3 * i + 2] = -1.20
    return p
