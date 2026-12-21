"""Project robot base into chase-camera frame to tune 'dog head at bottom center'; try EGL render."""
import sys, math, os
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, mujoco
import unified_fsm as U

fsm = U.UnifiedFSM(lane="lab", model="v454")
m = fsm.sim.model; d = fsm.sim.data
p = np.array(fsm.sim.root_xyz()); yaw = fsm.sim.yaw()
fwd_robot = np.array([math.cos(yaw), math.sin(yaw), 0.0])
W, H = 1280, 720
scene = mujoco.MjvScene(m, maxgeom=1000)
fovy = math.radians(m.vis.global_.fovy); aspect = W / H
th = math.tan(fovy / 2)


def setup(az, el, dist, lookat):
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.lookat[:] = lookat; cam.distance = dist; cam.azimuth = az; cam.elevation = el
    mujoco.mjv_updateCamera(m, d, cam, scene)
    return scene.camera[0]


def project(c, pt):
    rel = pt - c.pos
    depth = float(np.dot(rel, c.forward))
    right = np.cross(c.forward, c.up)
    x = float(np.dot(rel, right)) / depth / (th * aspect)
    y = float(np.dot(rel, c.up)) / depth / th
    return x, y, depth


print("fovy=%.1f aspect=%.3f" % (m.vis.global_.fovy, aspect), flush=True)
best = None
for ahead in (0.5, 0.7, 0.9, 1.1, 1.3):
    for zoff in (0.15, 0.25, 0.35, 0.45):
        for dist in (2.2, 2.6, 3.0, 3.4):
            for el in (-18.0, -22.0, -26.0, -30.0):
                look = p + fwd_robot * ahead + np.array([0, 0, zoff])
                c = setup(math.degrees(yaw), el, dist, look)
                x, y, dep = project(c, p + np.array([0, 0, 0.05]))
                # want x ~0, y ~ -0.55..-0.7 (NDC y; bottom = -1)
                err = abs(x) * 2 + abs(y + 0.62) + abs(dep - dist) * 0.15
                if dep > 0.5 and (best is None or err < best[0]):
                    best = (err, ahead, zoff, dist, el, x, y, dep, c.pos.copy())
print("BEST err=%.3f ahead=%.2f zoff=%.2f dist=%.2f el=%.1f -> base NDC x=%+.3f y=%+.3f depth=%.2f cam=(%+.2f,%+.2f,%.2f)" % (best[:8] + (best[8][0], best[8][1], best[8][2])), flush=True)
_, ahead, zoff, dist, el = best[:5]
look = p + fwd_robot * ahead + np.array([0, 0, zoff])
c = setup(math.degrees(yaw), el, dist, look)
for nm, pt in (("base", p + [0, 0, 0.05]), ("front_ground+1m", p + fwd_robot * 1.0 + [0, 0, -p[2]]),
               ("top_of_head", p + [0, 0, 0.35]), ("wheels", p + [0, 0, -0.4])):
    x, y, dep = project(c, pt); print("  %-16s NDC=(%+.3f,%+.3f) screen=(%.0f%%,%.0f%%) depth=%.2f" % (nm, x, y, (x + 1) * 50, (1 - y) * 50, dep), flush=True)
# try EGL/OSMesa render of tuned view
for gl in ("glfw", "egl", "osmesa"):
    try:
        os.environ["MUJOCO_GL"] = gl
        import subprocess
        code = (
            "import sys, math, numpy as np, mujoco, os; os.environ['MUJOCO_GL']='%s';"
            "sys.path.insert(0,'/home/robot/unified_fsm'); sys.path.insert(0,'/home/robot/unified_fsm/env');"
            "import unified_fsm as U; f=U.UnifiedFSM(lane='lab',model='v454'); m=f.sim.model; d=f.sim.data; p=np.array(f.sim.root_xyz()); yaw=f.sim.yaw();"
            "fw=np.array([math.cos(yaw),math.sin(yaw),0.0]); cam=mujoco.MjvCamera(); cam.type=mujoco.mjtCamera.mjCAMERA_FREE;"
            "cam.lookat[:]=p+fw*%.2f+np.array([0,0,%.2f]); cam.distance=%.2f; cam.azimuth=math.degrees(yaw); cam.elevation=%.1f;"
            "r=mujoco.Renderer(m,480,854); r.update_scene(d,camera=cam); img=r.render(); r.close();"
            "from PIL import Image; Image.fromarray(img).save('/tmp/chase/tuned_%s.png'); print('rendered',img.shape)"
        ) % (gl, ahead, zoff, dist, el, gl)
        env = dict(os.environ); env["DISPLAY"] = ":1" if gl == "glfw" else env.get("DISPLAY", "")
        out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=120, env=env)
        print("GL=%s rc=%d out=%s err=%s" % (gl, out.returncode, out.stdout.strip()[-400:], out.stderr.strip()[-300:]), flush=True)
        if out.returncode == 0: break
    except Exception as ex:
        print("GL", gl, "ex", ex, flush=True)
