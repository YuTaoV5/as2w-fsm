"""Render preview stills + short videos of the v398 unified world map."""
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
    a.flat_policy = "v398"
    a.no_heading_assist = False
    sim, skills = A.build(a)
    sim.model.vis.global_.offwidth = max(int(sim.model.vis.global_.offwidth), 1280)
    sim.model.vis.global_.offheight = max(int(sim.model.vis.global_.offheight), 720)
    return sim, A.FSM(sim, skills, "FACTORY_STAND")


def place(sim, x, y, yaw=0.0, z=0.45):
    d = sim.data
    d.qpos[:3] = [x, y, z]
    d.qpos[3:7] = [np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2)]
    d.qpos[sim.qadr] = A.STAND
    d.qvel[:] = 0.0
    mujoco.mj_forward(sim.model, d)


def warm(sim, fsm, n=25):
    for _ in range(n):
        sim.apply(fsm.step(np.zeros(3)))
        sim.step()


def stills():
    sim, fsm = build()
    place(sim, 0.0, 0.0)
    warm(sim, fsm)
    r = mujoco.Renderer(sim.model, 720, 1280)
    for camname in ("overview", "overview_lab", "overview_gravel", "overview_cones", "overview_flights"):
        cid = mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_CAMERA, camname)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        cam.fixedcamid = cid
        r.update_scene(sim.data, cam)
        img = r.render()
        iio.imwrite(os.path.join(OUT, "world_%s.png" % camname), img)
        print("[still]", camname, flush=True)
    r.close()


def video(name, x, y, yaw, cmd, secs):
    sim, fsm = build()
    place(sim, x, y, yaw)
    warm(sim, fsm)
    renderer = mujoco.Renderer(sim.model, 540, 960)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance = 3.2
    cam.azimuth = 135.0
    cam.elevation = -18.0
    writer = iio.get_writer(os.path.join(OUT, name + ".mp4"), fps=50,
                            codec="libx264", quality=7, macro_block_size=16)
    for k in range(int(secs / 0.02)):
        out = fsm.step(np.array(cmd, float))
        sim.apply(out)
        sim.step()
        p = sim.base_pos()
        cam.lookat[:] = [p[0], p[1], max(0.3, p[2])]
        renderer.update_scene(sim.data, cam)
        writer.append_data(renderer.render())
        if k % 100 == 0:
            print("[%s] t=%.1f pos=(%.2f,%.2f,%.2f) up=%.2f" % (name, k * 0.02, p[0], p[1], p[2], sim.upright()), flush=True)
    writer.close()
    renderer.close()
    print("[video]", name, flush=True)


if __name__ == "__main__":
    stills()
    video("world_gravel", -4.0, 8.4, 0.0, (0.4, 0, 0), 12.0)
    video("world_cone", 7.8, -0.3, np.pi / 2, (0.4, 0, 0), 9.0)
    video("world_flightB", -10.6, -2.0, 0.0, (0.4, 0, 0), 13.0)
    video("world_lab", 0.55, -3.0, 0.0, (0.4, 0, 0), 16.0)
