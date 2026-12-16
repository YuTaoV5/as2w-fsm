"""5-seed MuJoCo screen of exported stunt actor npz files (B = STUNT11 / L360dr)."""
import csv
import glob
import os
import sys
import numpy as np
import as2w_fsm as A

LOW = np.array([[-.785, -2., -2.7677]] * 2 + [[-.785, -1.3, -2.7677]] * 2).ravel()
HIGH = np.array([[.785, 3.492, -.8133]] * 2 + [[.785, 4.19, -.8133]] * 2).ravel()
SPEED = np.array([25., 25., 16.67] * 4 + [98.47] * 4)
JIT = float(os.environ.get("JIT", "0.008"))
ORIG = A.StuntMimic._reset_robot


def elu(x):
    return np.where(x > 0, x, np.expm1(np.minimum(x, 0)))


class NpActor:
    def __init__(self, path):
        d = np.load(path)
        self.w = [d[f"mlp_{i}_weight"] for i in (0, 2, 4, 6)]
        self.b = [d[f"mlp_{i}_bias"] for i in (0, 2, 4, 6)]

    def __call__(self, obs):
        h = np.asarray(obs, np.float32)
        for i in range(3):
            h = elu(h @ self.w[i].T + self.b[i])
        return h @ self.w[3].T + self.b[3]


def run_one(actor, seed):
    a = type("Args", (), {})()
    a.root = "."
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = "flat/as2w_terrain.xml"
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    for _ in range(100):
        sim.apply(fsm.step(np.zeros(3)))
        sim.step()

    def patched(self):
        ORIG(self)
        rng = np.random.default_rng(seed)
        q = sim.data.qpos[sim.qadr].copy()
        q[:12] += rng.normal(0.0, JIT, 12)
        sim.data.qpos[sim.qadr] = q
        A.mujoco.mj_forward(sim.model, sim.data)

    A.StuntMimic._reset_robot = patched
    sk = skills["STUNT11"]
    sk.cfg["policy"] = actor
    fsm.switch("STUNT11")
    rows, states = [], []
    for k in range(400):
        out = fsm.step(np.zeros(3))
        sim.apply(out)
        sim.step()
        p = sim.base_pos()
        q = sim.data.qpos[3:7].copy()
        rows.append([k * 0.02, sim.upright(), *p, *q, *sim.q16(), *sim.dq16()])
        states.append(fsm.name)
    arr = np.array(rows)
    q = arr[:, 9:21]
    dq = arr[:, 25:41]
    exc = np.clip(np.maximum(q - HIGH, LOW - q), 0, None)[:128]
    speed = (np.abs(dq[:128]) / SPEED).max()
    quat = arr[:, 5:9]
    a0 = quat[0]
    scalar = (quat * a0).sum(1)
    vector = a0[0] * quat[:, 1:] - quat[:, :1] * a0[1:] - np.cross(quat[:, 1:], a0[1:])
    wind = 2 * np.unwrap(np.arctan2(-vector[:, 0], scalar), period=np.pi)
    bad = any(str(s) in ("PASSIVE", "GETUP") for s in states)
    return dict(seed=seed, state=str(states[-1]), bad=bool(bad),
                q=float(exc.max()), speed=float(speed), wind=float(np.degrees(wind[-1])),
                up=float(arr[-1, 1]), z=float(arr[-1, 4]), min_up=float(arr[:, 1].min()))


def main():
    files = sorted(glob.glob("/home/robot/as2w_fsm/stunt_scan/run*.npz"))
    if len(sys.argv) > 1:
        files = sorted(glob.glob(sys.argv[1]))
    nseed = int(os.environ.get("NS", "5"))
    csv_path = os.environ.get("CSV", "")
    rows_out = []
    for f in files:
        actor = NpActor(f)
        ms = [run_one(actor, s) for s in range(nseed)]
        ok = sum(1 for m in ms if not m["bad"] and m["state"] == "FACTORY_STAND" and m["q"] <= 0.025)
        qs = [m["q"] for m in ms]
        ups = [m["up"] for m in ms]
        ws = [m["wind"] for m in ms]
        mus = [m["min_up"] for m in ms]
        zs = [m["z"] for m in ms]
        line = (f"{os.path.basename(f)} pass {ok}/{nseed} "
                f"q[{min(qs):.4f},{max(qs):.4f}] up[{min(ups):.3f},{max(ups):.3f}] "
                f"z[{min(zs):.3f},{max(zs):.3f}] "
                f"wind[{min(ws):.1f},{max(ws):.1f}] minup[{min(mus):.3f}] "
                f"bad {sum(m['bad'] for m in ms)}")
        print(line, flush=True)
        for m in ms:
            rows_out.append([os.path.basename(f), m["seed"], m["state"], int(m["bad"]),
                             round(m["q"], 4), round(m["speed"], 3), round(m["wind"], 1),
                             round(m["up"], 3), round(m["z"], 3), round(m["min_up"], 3)])
    print("DONE", len(files), "files", flush=True)
    if csv_path:
        with open(csv_path, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["file", "seed", "state", "bad", "q_excess", "peak_speed", "wind_deg", "final_up", "final_z", "min_up"])
            w.writerows(rows_out)


if __name__ == "__main__":
    main()
