"""Diagnose BACKFLIP / SIDEFLIP / SPIN trajectories on unified vs legacy baseline."""
import argparse
import csv
import importlib.util
import math
import sys

import numpy as np

ROOT = "/home/robot/as2w_fsm"


class Args:
    pass


def load_mod(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    sys.modules[name] = m
    spec.loader.exec_module(m)
    return m


def quat_to_pyr(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mod", default="as2w_fsm")
    ap.add_argument("--model", default="flat/as2w_scene_official.xml")
    ap.add_argument("--skill", default="BACKFLIP")
    ap.add_argument("--dur", type=float, default=4.0)
    ap.add_argument("--out", default="/tmp/diag_flip.csv")
    a = ap.parse_args()
    path = f"{ROOT}/{'as2w_fsm.py' if a.mod == 'as2w_fsm' else a.mod + '.py'}"
    A = load_mod(a.mod, path)
    args = Args()
    args.root = ROOT
    args.model = a.model
    args.no_auto_glide = False
    args.trick = "sit"
    args.flat_policy = "v449"
    args.no_heading_assist = False
    args.heading_assist = False
    args.no_lateral_feedback = False
    args.no_stair_assist = False
    args.no_input_filter = False
    args.gamepad_dev = ""
    args.no_gamepad = True
    args.log = ""
    sim, skills = A.build(args)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    d = sim.data
    d.qpos[:3] = [6.0, -8.0, 0.45]
    d.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    A.mujoco.mj_forward(sim.model, d)
    rows = []
    cmd0 = np.zeros(3)

    def step(t):
        out = fsm.step(cmd0)
        if getattr(sim, "self_stepped", False):
            sim.self_stepped = False
        else:
            sim.apply(out)
            sim.step()
        sk = fsm.skills.get(fsm.name)
        r, p, y = quat_to_pyr(d.qpos[3:7])
        rows.append(dict(t=round(t, 3), state=fsm.name,
                         phase=getattr(sk, "phase", ""), frame=getattr(sk, "frame", ""),
                         x=round(float(d.qpos[0]), 4), y=round(float(d.qpos[1]), 4), z=round(float(d.qpos[2]), 4),
                         roll=round(r, 2), pitch=round(p, 2), yaw=round(y, 2),
                         up=round(float(sim.upright()), 4),
                         pose=tuple(round(float(v), 3) for v in d.qpos[sim.qadr][:12])))

    t = 0.0
    fsm.request("FACTORY_STAND")
    for _ in range(int(round(0.5 / A.CTRL_DT))):
        step(t); t += A.CTRL_DT
    if a.skill != "NONE":
        fsm.request(a.skill)
        for _ in range(int(round(a.dur / A.CTRL_DT))):
            step(t); t += A.CTRL_DT
    keys = ["t", "state", "phase", "frame", "x", "y", "z", "roll", "pitch", "yaw", "up"]
    with open(a.out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader(); w.writerows(rows)
    print(f"mod={a.mod} model={a.model} skill={a.skill} -> {a.out} ({len(rows)} rows)")
    # summary
    print("  max z", max(r["z"] for r in rows), "min up", min(r["up"] for r in rows),
          "end state", fsm.name, "end pos", [round(float(x), 3) for x in d.qpos[:3]],
          "end up", round(float(sim.upright()), 3))
    # print sparse timeline
    for r in rows[::max(1, len(rows) // 28)]:
        print(f"   t={r['t']:.2f} {r['state']:<13} {str(r['phase']):<5} fr={str(r['frame']):<3} "
              f"pos=({r['x']:.2f},{r['y']:.2f},{r['z']:.2f}) pitch={r['pitch']:6.1f} up={r['up']:.2f}")


if __name__ == "__main__":
    main()
