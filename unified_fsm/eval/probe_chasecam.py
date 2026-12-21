"""Determine MuJoCo free-camera azimuth convention and render chase-camera candidates."""
import sys, math, os
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, mujoco
import unified_fsm as U

fsm = U.UnifiedFSM(lane="lab", model="v454")
m = fsm.sim.model; d = fsm.sim.data
p = fsm.sim.root_xyz(); yaw = fsm.sim.yaw()
print("base=(%.2f,%.2f,%.2f) yaw=%.1f deg" % (p[0], p[1], p[2], math.degrees(yaw)), flush=True)

scene = mujoco.MjvScene(m, maxgeom=1000)
def cam_pos(az, el, dist, lookat):
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = lookat; cam.distance = dist; cam.azimuth = az; cam.elevation = el
    mujoco.mjv_updateCamera(m, d, cam, scene)
    return np.array(scene.camera[0].pos), np.array(scene.camera[0].forward), cam

for az in (0.0, 90.0, 180.0, 270.0):
    pos, fwd, cam = cam_pos(az, -20.0, 2.5, np.array([p[0], p[1], p[2] + 0.2]))
    print("az=%5.1f el=-20 dist2.5 lookat=base+.2 -> pos=(%+.2f,%+.2f,%.2f) fwd=(%+.2f,%+.2f,%+.2f)" % (az, pos[0], pos[1], pos[2], fwd[0], fwd[1], fwd[2]), flush=True)

# render candidates
r = mujoco.Renderer(m, 480, 720)
os.makedirs("/tmp/chase", exist_ok=True)
cands = [
    ("A_az180_lookbase", 180.0, -20.0, 2.5, np.array([p[0], p[1], p[2] + 0.15])),
    ("B_az180_lookahead", 180.0, -22.0, 2.6, np.array([p[0] + 1.0, p[1], p[2] + 0.35])),
    ("C_az0", 0.0, -20.0, 2.5, np.array([p[0], p[1], p[2] + 0.15])),
    ("D_az270", 270.0, -20.0, 2.5, np.array([p[0], p[1], p[2] + 0.15])),
]
for name, az, el, dist, look in cands:
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = look; cam.distance = dist; cam.azimuth = az; cam.elevation = el
    r.update_scene(d, camera=cam)
    img = r.render()
    import imageio.v3 as iio
    iio.imwrite("/tmp/chase/%s.png" % name, img)
    print("rendered", name, img.shape, flush=True)
r.close()
