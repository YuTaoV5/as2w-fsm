import sys, math
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, mujoco
import unified_fsm as U
fsm = U.UnifiedFSM(lane="lab", model="v454")
m = fsm.sim.model; d = fsm.sim.data; p = np.array(fsm.sim.root_xyz()); yaw = fsm.sim.yaw()
fw = np.array([math.cos(yaw), math.sin(yaw), 0.0])
scene = mujoco.MjvScene(m, maxgeom=1000); th = math.tan(math.radians(m.vis.global_.fovy) / 2); aspect = 1280 / 720

def proj(ahead, zoff, dist, el):
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = p + fw * ahead + np.array([0, 0, zoff]); cam.distance = dist; cam.azimuth = math.degrees(yaw); cam.elevation = el
    mujoco.mjv_updateCamera(m, d, cam, scene); c = scene.camera[0]
    def pj(pt):
        rel = pt - c.pos; dep = float(np.dot(rel, c.forward)); right = np.cross(c.forward, c.up)
        return float(np.dot(rel, right)) / dep / (th * aspect), float(np.dot(rel, c.up)) / dep / th
    bx, by = pj(p + [0, 0, 0.05]); wx, wy = pj(p + [0, 0, -0.42]); hx, hy = pj(p + [0, 0, 0.32])
    return bx, by, wx, wy, hx, hy

best = None
for ahead in (0.45, 0.55, 0.65, 0.75):
    for zoff in (0.35, 0.42, 0.50):
        for dist in (2.6, 2.8, 3.0, 3.2):
            for el in (-24.0, -27.0, -30.0, -33.0):
                bx, by, wx, wy, hx, hy = proj(ahead, zoff, dist, el)
                # base ~ bottom 20% (y -0.60), wheels fully visible above bottom edge (>= -0.96), head ~ lower 1/3 (y -0.45..-0.2)
                err = abs(bx) * 3 + abs(by + 0.60) * 2 + abs(wy + 0.90) * 0.3 + max(0, -0.97 - wy) * 5
                if best is None or err < best[0]: best = (err, ahead, zoff, dist, el, bx, by, wx, wy, hx, hy)
print("PICK err=%.3f ahead=%.2f zoff=%.2f dist=%.2f el=%.0f | base(%.0f%%,%.0f%%) wheels(%.0f%%,%.0f%%) head(%.0f%%,%.0f%%)" % (
    best[0], best[1], best[2], best[3], best[4], (best[5]+1)*50, (1-best[6])*50, (best[7]+1)*50, (1-best[8])*50, (best[9]+1)*50, (1-best[10])*50), flush=True)
