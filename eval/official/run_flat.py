"""Run the flatstep policy through the official AS2WSim + s2s_common chain."""
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.argv = [sys.argv[0]] + sys.argv[1:]

import s2s_common as C          # noqa: E402
from flat_sim import AS2WSim     # noqa: E402

RATES = (np.array([4.0, 3.0, 6.0]), np.array([5.0, 3.0, 6.0]))


def make_policy(path):
    import onnxruntime as ort
    so = ort.SessionOptions()
    so.intra_op_num_threads = 1
    so.inter_op_num_threads = 1
    sess = ort.InferenceSession(str(path), sess_options=so,
                                providers=["CPUExecutionProvider"])
    name = sess.get_inputs()[0].name

    def run(obs):
        x = np.asarray(obs, dtype=np.float32).reshape(1, -1)
        return np.asarray(sess.run(None, {name: x})[0][0], dtype=np.float64)
    return run


def run_case(pol, cmd_at, dur, label, seed=1):
    sim = AS2WSim()
    sim.reset(seed=seed, settle_steps=C.N_SETTLE)
    prev_a = np.zeros(16, dtype=np.float32)
    shaped = np.zeros(3)
    up_min, x0, y0 = 1.0, None, None
    for k in range(int(round(dur / C.POLICY_DT))):
        t = k * C.POLICY_DT
        q, dq, ang, grav, lin, quat, pos = sim.read()
        if x0 is None:
            x0, y0 = float(pos[0]), float(pos[1])
        target = np.asarray(cmd_at(t), dtype=float)
        speeding = (shaped * target >= 0) & (np.abs(target) > np.abs(shaped))
        rate = np.where(speeding, RATES[0], RATES[1])
        shaped = shaped + np.clip(target - shaped, -rate * C.POLICY_DT,
                                  rate * C.POLICY_DT)
        obs = C.build_obs(q, dq, ang, grav, shaped, prev_a)
        raw = pol(obs)
        prev_a = np.asarray(raw, dtype=np.float32)
        q_tgt, dq_tgt = C.decode_action(raw)
        sim.step_targets(q_tgt, dq_tgt)
        up_min = min(up_min, float(-grav[2]))
    q, dq, ang, grav, lin, quat, pos = sim.read()
    print("%-18s up_min=%.3f dx=%+.2f dy=%+.2f falls=%s"
          % (label, up_min, float(pos[0]) - x0, float(pos[1]) - y0,
             "NO" if up_min > 0.5 else "YES"), flush=True)
    return up_min


def ramp(v, t, t0=1.0, tau=0.4):
    if t < t0:
        return v * 0.0
    return v * min(1.0, max(0.0, (t - t0) / tau))


def main():
    pol = make_policy(HERE.parent / "policies" / "flatstep.onnx")
    run_case(pol, lambda t: (0, 0, 0), 6.0, "zero hold")
    run_case(pol, lambda t: (ramp(0.3, t), 0, 0), 8.0, "vx +0.3")
    run_case(pol, lambda t: (ramp(0.3, t), ramp(0.3, t), 0), 8.0, "vy +0.3")
    run_case(pol, lambda t: (ramp(0.3, t), -ramp(0.3, t), 0), 8.0, "vy -0.3")
    run_case(pol, lambda t: (ramp(0.3, t), 0, ramp(0.3, t)), 8.0, "wz +0.3")
    run_case(pol, lambda t: (ramp(0.3, t), 0, -ramp(0.3, t)), 8.0, "wz -0.3")
    run_case(pol, lambda t: (ramp(0.8, t), 0, 0), 8.0, "vx +0.8")


if __name__ == "__main__":
    main()
