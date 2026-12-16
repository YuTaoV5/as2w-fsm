"""Render demo videos: flat walk, backflip, sideflip."""
import os
import numpy as np
import mujoco
import imageio.v2 as iio
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
import sys
sys.path.insert(0, str(ROOT))
import as2w_fsm as A


class Args:
    pass


OUT = str(ROOT / "videos")
os.makedirs(OUT, exist_ok=True)


def build():
    a = Args()
    a.root = str(ROOT)
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = "flat/as2w_scene.xml"
    sim, skills = A.build(a)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    for _ in range(50):
        sim.apply(fsm.step(np.zeros(3)))
        sim.step()
    return sim, skills, fsm


def record(name, plan, seconds, fps=50):
    """plan: list of (state, cmd) segments in ticks; rendered at 50 fps."""
    sim, skills, fsm = build()
    renderer = mujoco.Renderer(sim.model, 540, 960)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance = 3.0
    cam.azimuth = 135.0
    cam.elevation = -16.0
    writer = iio.get_writer(os.path.join(OUT, name + ".mp4"), fps=fps,
                            codec="libx264", quality=7, macro_block_size=16)
    n = int(seconds * fps)
    tick = 0
    for state, cmd, dur in plan:
        fsm.switch(state) if fsm.name != state else None
        for _ in range(int(dur * fps)):
            out = fsm.step(np.array(cmd, float))
            if getattr(sim, "self_stepped", False):
                sim.self_stepped = False
            else:
                sim.apply(out)
                sim.step()
            p = sim.base_pos()
            cam.lookat[:] = [p[0], p[1], max(0.25, p[2])]
            renderer.update_scene(sim.data, cam)
            writer.append_data(renderer.render())
            tick += 1
    writer.close()
    renderer.close()
    print(f"[video] {name}: {tick} frames -> {OUT}/{name}.mp4", flush=True)


if __name__ == "__main__":
    # 1) flat walk: forward, then lateral, then turn
    record("walk", [("FACTORY_STAND", (0, 0, 0), 1.0),
                    ("FLATWALK", (0.8, 0, 0), 3.0),
                    ("FLATWALK", (0.8, 0.4, 0), 2.0),
                    ("FLATWALK", (0.4, 0, 0.8), 2.0)], 8.0)
    # 2) backflip
    record("backflip", [("FACTORY_STAND", (0, 0, 0), 1.0),
                        ("BACKFLIP", (0, 0, 0), 3.0),
                        ("FACTORY_STAND", (0, 0, 0), 1.0)], 5.0)
    # 3) sideflip
    record("sideflip", [("FACTORY_STAND", (0, 0, 0), 1.0),
                        ("SIDEFLIP", (0, 0, 0), 3.0),
                        ("FACTORY_STAND", (0, 0, 0), 1.0)], 5.0)
