"""Unit-test FlatWalkY23 (v398) logic without MuJoCo (fake sim + fake policy)."""
import importlib.util
import sys
import types

import numpy as np

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))

sys.modules["mujoco"] = types.ModuleType("mujoco")

p = _os.path.join(_os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))), "as2w_fsm.py")
spec = importlib.util.spec_from_file_location("as2w_fsm", p)
A = importlib.util.module_from_spec(spec)
spec.loader.exec_module(A)


class FakeData:
    def __init__(self):
        self.xmat = np.zeros((2, 9))
        self.xmat[1] = np.eye(3).reshape(9)
        self.qvel = np.zeros(6)
        self.qpos = np.zeros(7)
        self.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]


class FakeSim:
    def __init__(self):
        self.data = FakeData()
        self.base = 1

    def angvel_b(self):
        return np.zeros(3)

    def gravity_b(self):
        return np.array([0.0, 0.0, -1.0])

    def q16(self):
        return A.STAND.copy() + 0.01

    def dq16(self):
        return np.zeros(16)

    def upright(self):
        return 1.0

    def set_gains(self, kp, kd):
        pass

    def set_yaw(self, yaw):
        self.data.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]


class FakePolicy:
    def __init__(self, raw=None, next_mem=None):
        self.calls = []
        self.raw = raw if raw is not None else np.zeros(16, np.float32)
        self.next_mem = next_mem

    def __call__(self, obs, mem):
        self.calls.append((obs.copy(), mem.copy()))
        if self.next_mem is not None:
            nxt = np.asarray(self.next_mem, np.float32).reshape(1, 4)
        else:
            nxt = mem.copy()
        return self.raw[None, :].copy(), nxt


# ---- basic: obs layout / action scaling / raw-action history
sim = FakeSim()
raw = np.zeros(16, np.float32); raw[0] = 1.0; raw[1] = 2.0; raw[12] = 1.0
pol = FakePolicy(raw=raw)
sk = A.FlatWalkY23(sim, {"policy_mem": pol, "heading_assist": True})
sk.enter()
assert np.allclose(sk.memory, 0), sk.memory
assert sk.status().startswith("v398"), sk.status()
target = sk.step(np.array([0.4, 0.0, 0.0]))
obs, mem = pol.calls[-1]
assert obs.shape == (1, 342), obs.shape
assert np.allclose(mem[0], 0), mem
fr = obs[0].reshape(6, 57)
assert np.allclose(fr[0], fr[5]), "first frame repeated in history"
# obs: first tick shaped vx = 4*0.02 = 0.08
assert abs(fr[0, 6] - 0.08) < 1e-6, fr[0, 6]
# q rel default: legs = 0.01, wheels 0
assert np.allclose(fr[0, 9:21], 0.01), fr[0, 9:21]
assert np.allclose(fr[0, 21:25], 0.0)
assert np.allclose(fr[0, 41:57], 0.0), "initial last_action = 0"
# action scaling: hip raw 1.0 -> scaled 0.5 -> 0.25*0.5 = 0.125
assert abs(target[0] - (A.FLAT_DEFAULT[0] + 0.125)) < 1e-6, target[0]
# thigh raw 2.0 -> scaled 2.0 -> 0.25*2 = 0.5
assert abs(target[1] - (A.FLAT_DEFAULT[1] + 0.5)) < 1e-6, target[1]
# wheel raw 1.0 -> scaled 0.5 -> 10*0.5 = 5.0
assert abs(target[12] - 5.0) < 1e-6, target[12]

# ---- second tick: raw action history fed back, newest first
sk.step(np.array([0.4, 0.0, 0.0]))
obs2, _ = pol.calls[-1]
fr2 = obs2[0].reshape(6, 57)
assert np.allclose(fr2[0, 41:57], raw), "raw action fed back"
assert np.allclose(fr2[1], fr[0]), "history shifts"
assert abs(obs2[0, 6] - 0.16) < 1e-6, obs2[0, 6]   # second tick shaped vx

# ---- memory passthrough verbatim
pol2 = FakePolicy(next_mem=[1.0, 2.0, 3.0, 4.0])
sk2 = A.FlatWalkY23(FakeSim(), {"policy_mem": pol2})
sk2.enter()
sk2.step(np.array([0.0, 0.0, 0.0]))
assert np.allclose(sk2.memory, [1, 2, 3, 4]), sk2.memory
sk2.step(np.array([0.0, 0.0, 0.0]))
assert np.allclose(pol2.calls[-1][1][0], [1, 2, 3, 4]), pol2.calls[-1][1]

# ---- heading assist: no adjust while vx_cmd <= 0.17; active after; uses ref-yaw
sim3 = FakeSim()
pol3 = FakePolicy()
sk3 = A.FlatWalkY23(sim3, {"policy_mem": pol3, "heading_assist": True})
sk3.enter()
sk3.step(np.array([0.1, 0.0, 0.2]))          # vx small -> no adjust
fr = pol3.calls[-1][0][0].reshape(6, 57)
assert abs(fr[0, 8] - 0.12) < 1e-6, fr[0, 8]   # shaped wz = 6*0.02, no adjust
assert abs(sk3.heading_ref - (0.02 * 0.12)) < 1e-9, sk3.heading_ref   # integrates shaped wz
# walk forward a few ticks to let shaped vx pass 0.17, then turn the robot
for _ in range(4):
    sk3.step(np.array([0.4, 0.0, 0.0]))
sim3.set_yaw(0.3)                             # robot yaw drifted +0.3 rad
sk3.step(np.array([0.4, 0.0, 0.0]))
fr = pol3.calls[-1][0][0].reshape(6, 57)
# heading_ref is ~0 (no wz commanded) ; err = -0.3 ; adjust = clip(4*-0.3, +-0.25) = -0.25
assert abs(fr[0, 8] - (sk3.shaped[2] - 0.25)) < 1e-6, (fr[0, 8], sk3.shaped, sk3.heading_ref)
# previous frames keep their own corrected cmd (no retroactive change)
assert abs(fr[1, 8] - 0.0096) < 1e-6, fr[1, 8]   # previous frame kept its own (small) adjust
# turning: commanded wz integrates into ref; after turn ref != 0
for _ in range(10):
    sk3.step(np.array([0.4, 0.0, 0.4]))
assert 0.06 < sk3.heading_ref < 0.10, sk3.heading_ref
# disable assist -> no adjust
sim4 = FakeSim(); sim4.set_yaw(0.4)
pol4 = FakePolicy()
sk4 = A.FlatWalkY23(sim4, {"policy_mem": pol4, "heading_assist": False})
sk4.enter()
for _ in range(5):
    sk4.step(np.array([0.4, 0.0, 0.0]))
fr = pol4.calls[-1][0][0].reshape(6, 57)
assert abs(fr[0, 8] - 0.0) < 1e-6, fr[0, 8]

# ---- clip scaled action: raw=500 hip -> scaled clip 100 -> 0.25*100 = 25
sim5 = FakeSim()
raw5 = np.zeros(16, np.float32); raw5[0] = 500.0; raw5[12] = 500.0
pol5 = FakePolicy(raw=raw5)
sk5 = A.FlatWalkY23(sim5, {"policy_mem": pol5})
sk5.enter()
t5 = sk5.step(np.array([0.0, 0.0, 0.0]))
assert abs(t5[0] - (A.FLAT_DEFAULT[0] + 25.0)) < 1e-6, t5[0]
assert abs(t5[12] - 1000.0) < 1e-3, t5[12]   # 10 * clip(0.5*500, +-100) = 1000
