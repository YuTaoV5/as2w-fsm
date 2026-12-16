"""Render y21 flat policy climbing the real lab stairs (real_course scene)."""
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


def main():
    a = Args()
    a.root = str(ROOT)
    a.no_auto_glide = False
    a.trick = "sit"
    a.model = "eval/real_course/as2w_real_course.xml"
    sim, skills = A.build(a)
    # make sure the offscreen framebuffer is large enough for 960x540
    sim.model.vis.global_.offwidth = max(int(sim.model.vis.global_.offwidth), 960)
    sim.model.vis.global_.offheight = max(int(sim.model.vis.global_.offheight), 540)
    fsm = A.FSM(sim, skills, "FACTORY_STAND")
    for _ in range(50):
        sim.apply(fsm.step(np.zeros(3)))
        sim.step()
    fsm.switch("FLATWALK")
    renderer = mujoco.Renderer(sim.model, 540, 960)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance = 3.4
    cam.azimuth = 135.0
    cam.elevation = -14.0
    writer = iio.get_writer(os.path.join(OUT, "stairs_y21.mp4"), fps=50,
                            codec="libx264", quality=7, macro_block_size=16)
    cmd = np.array([0.30, 0.0, 0.0])
    for k in range(900):
        out = fsm.step(cmd)
        sim.apply(out)
        sim.step()
        p = sim.base_pos()
        cam.lookat[:] = [p[0], p[1], max(0.3, p[2])]
        renderer.update_scene(sim.data, cam)
        writer.append_data(renderer.render())
        if k % 100 == 0:
            print("[stairs] t=%.1f pos=(%.2f, %.2f, %.2f) up=%.2f" % (
                k * 0.02, p[0], p[1], p[2], sim.upright()), flush=True)
    writer.close()
    renderer.close()
    print("[stairs] video ->", os.path.join(OUT, "stairs_y21.mp4"))


if __name__ == "__main__":
    main()
