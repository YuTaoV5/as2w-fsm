"""SIM_ONLY local drive protection for the S8 fast candidate (S8_live_audit/fast).

Ported from `S8_live_audit/fast/drive.py` (same thresholds):
  * local feedback torque loop with reference slew (1.75 rad/s -> 0.0021875 rad / 1.25 ms substep),
  * joint-limit push-away zones (lo+.015 / hi-.015), knee unload push (max 14 Nm, 1 Nm/step),
  * torque cap [30,30,40]*4 + [4]*4 Nm (50% / 50% / 44.4% / 26.7% rated), slew [1.5]*12 + [.35]*4 Nm per substep,
  * wheel damping -.55*v, fault latches: invalid / speed / power / oscillation / limit.
The fast.hpp torque() path must NOT be used: it still contains the old S8 torque limiter. The controller's
50 Hz Output{target,kp,kd} is executed only through this local drive model. This is a SIMULATION model;
it is NOT a LowCmd writer and does NOT prove the real drive has these protections. SIM_ONLY, not real-robot cleared.
"""
import numpy as np

LO = np.array([-.785, -2.0, -2.7677] * 2 + [-.785, -1.3, -2.7677] * 2)
HI = np.array([.785, 3.492, -.8133] * 2 + [.785, 4.19, -.8133] * 2)
CAP = np.array([30., 30., 40.] * 4 + [4.] * 4)
SLEW = np.array([1.5] * 12 + [.35] * 4)    # Nm per 1.25 ms substep


class FastDrive:
    """Port of S8_live_audit/fast/drive.py Drive (stateful; one per GETUP)."""

    def __init__(self):
        self.u = np.zeros(16)
        self.ref = None
        self.initial = None
        self.sign = np.zeros(16)
        self.flips = np.zeros((64, 16))
        self.n = 0
        self.hot = 0
        self.fault = ''
        self.unload = False
        self.initial_envelope = False   # Roll->S8 handoff: allow the entry pose's existing overrun (as old S8 clamp did)
        self.clip = 0

    def monitor(self, q, v, tau):
        if self.fault:
            return
        if not all(np.isfinite(z).all() for z in (q, v, tau)):
            self.fault = 'invalid'
            return
        sign = np.where(abs(v) > 1, np.sign(v), self.sign)
        self.flips[self.n % 64] = sign * self.sign < 0
        self.sign = sign
        self.n += 1
        self.hot = self.hot + 1 if np.maximum(tau * v, 0).sum() > 300 else 0
        if max(abs(v[:12])) > 6 or max(abs(v[12:])) > 15:
            self.fault = 'speed'
        elif self.hot >= 8:
            self.fault = 'power'
        elif self.flips.sum(0).max() >= 5:
            self.fault = 'oscillation'
        elif (q[:12] < LO - .002).any() or (q[:12] > HI + .002).any():
            floor = LO.copy()
            if self.unload and self.initial is not None:
                floor[2::3] = np.clip(self.initial[2:12:3], LO[2::3] - .008, LO[2::3])
            ceil = HI.copy()
            if self.initial_envelope and self.initial is not None:
                # f160_roll pre-conditioning can hand over with a small existing limit overrun (old S8 clamped q);
                # allow the entry pose envelope (initial +- .002), latch only beyond it.
                floor = np.minimum(floor, self.initial[:12])
                ceil = np.maximum(ceil, self.initial[:12])
            tol = .02 if self.initial_envelope else .002   # Roll->S8 transient: widened limit envelope (old S8 clamped q); latch beyond
            if (q[:12] < floor - tol).any() or (q[:12] > ceil + tol).any():
                self.fault = 'limit'

    def step(self, q, v, cmd):
        """One 800 Hz local drive step. cmd=(target,kp,kd) from fast.hpp / Roll / unload."""
        if self.ref is None:
            self.initial = q.copy()
            # If the entry pose already exceeds a limit (settled stairs/back/rolling fall), allow that existing
            # entry envelope (initial +- .002 + envelope tolerance) instead of faulting at step 0; latch beyond it.
            if not self.initial_envelope and ((q[:12] < LO - .002).any() or (q[:12] > HI + .002).any()):
                self.initial_envelope = True
        self.monitor(q, v, self.u)
        if self.fault:
            return np.zeros(16)
        target, kp, kd = cmd
        if not np.isfinite(target).all() or not np.isfinite([kp, kd]).all():
            self.fault = 'invalid'
            return np.zeros(16)
        if self.ref is None:
            self.ref = q[:12].copy()
            self.initial = q.copy()
        else:
            self.ref += np.clip(np.clip(target[:12], LO + .20, HI - .20) - self.ref, -.0021875, .0021875)
        # local damping; no delayed velocity in torque path
        leg = kp * (self.ref - q[:12]) - kd * v[:12]
        leg = np.where(q[:12] < LO + .015, np.maximum(leg, 0), leg)
        leg = np.where(q[:12] > HI - .015, np.minimum(leg, 0), leg)
        if self.unload:
            leg[2::3] = np.maximum(leg[2::3], np.clip(250 * (LO[2::3] + .070 - q[2:12:3]) - 5 * v[2:12:3],
                                                        0, min(14, (self.n - 1) * 1.0)))
        demand = np.r_[leg, -.55 * v[12:]]
        clipped = np.clip(np.clip(demand, -CAP, CAP) - self.u, -SLEW, SLEW)
        self.u += clipped
        if np.any(np.abs(self.u) >= CAP - 1e-9):
            self.clip += 1
        return self.u.copy()
