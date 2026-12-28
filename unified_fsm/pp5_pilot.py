"""PP5 composite controller in the unified FSM (SIM_ONLY / HOLD).

PP5 package: `HIM-D04-032-PP5-SIM_ONLY-20261228.zip`
  - controller: `rc2_pp5/pp5.py` exact copy (SHA256 19d95955c7dcf2e5de24cdc8b5d4ebaa8ed2b0f73085a38f94f783252d29817c)
  - high   = D04 joint01 student_032      (0a7eb835…; current `self.d04`)
  - stable = D01 dag2 (D01 DAgger2)       (a3d905fe…; current `self.p9500`)
  - slow   = D03 long01 ppo_0100          (019d7961…; `self.d03`)
  - all three use the SAME HIM342 contract and ONE shared 342-dim history: the high/student_032
    OwnObserver builds the history; all three ONNX heads read that same x; the fused executed action
    is written back to the shared history (`obs.set_last_action`) for the next tick.
  - targets: leg = sim.default + 0.25*a[:12]; wheel = 10*a[12:]; apply_targets; sim.step(4).
  - no clamp, no soft limits, legs 55/2, wheels 0/2, 50/200 Hz, no heading / gait clock.
  - `Transition` implements PP5 (dwell 16, yaw_scale .78, descending yaw smoothing .21, rising .40/.12,
    posture recovery, zero-stick coast .90, per-frame leg .08 rad / wheel 3.5 rad/s smoothing).
This wrapper does NOT alter pp5.py logic; it only adapts model/sim objects to its expected interface
(w2pilot.sess / .inp / .obs / .reset() and sim.parts() / .default / .apply_targets() / .step(4)).
"""
import numpy as np

from rc2_pp5.pp5 import Transition, targets

HIM_FLAGS = {"leg_scale": [0.25] * 12, "vel_scale": 10.0}


class PP5Pilot:
    """PP5 transition over three HIM342 W2Pilot-like agents; one shared history (high observer)."""

    def __init__(self, sim, high, stable, slow, variant="pp5"):
        if variant != "pp5":
            raise ValueError("PP5Pilot only enables verified variant 'pp5' (raw/hard are diagnostics, not exposed)")
        self.sim = sim
        self.high = high       # D04 student_032 (owns the shared OwnObserver)
        self.low = stable      # D01 dag2
        self.slow = slow       # D03 ppo_0100
        self.variant = variant
        self.t = Transition(high, stable, slow, variant)
        self.last_action = np.zeros(16)
        self.last_aux = None
        self.steps = 0

    def reset(self):
        self.t.reset()                 # calls high.reset() (shared history + last_a reset)
        self.low.reset()
        self.slow.reset()
        self.last_action = np.zeros(16)
        self.last_aux = None
        self.steps = 0

    def step(self, cmd):
        parts = self.sim.parts()
        a, aux = self.t.action(parts, np.asarray(cmd, dtype=float), self.sim.default)
        leg, wheel = targets(a, self.sim.default, HIM_FLAGS)
        self.sim.apply_targets(leg, wheel)
        self.sim.step(4)
        self.last_action = a
        self.last_aux = aux
        self.steps += 1
        return dict(a=a, aux=aux)
