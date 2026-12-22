"""New unified_fsm video with joint-torque magnitude colour overlay (P3, offscreen MuJoCo + PIL + imageio-ffmpeg).

Run (on P3, GUI may be running; uses its own offscreen GL context via GLFW on DISPLAY=:1):
  DISPLAY=:1 MUJOCO_GL=glfw /home/robot/venvs/mujoco/bin/python make_torque_video.py \
      --out videos/new_unified_v454_k1012_torque.mp4 --poster videos/new_unified_v454_k1012_torque_poster.png
"""
import argparse
import math
import os
import sys
import time

os.environ.setdefault("MUJOCO_GL", "glfw")
import numpy as np
import mujoco
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "env"))
import unified_fsm as U

W, H = 1280, 720
FPS = 50
LEGS = ["FL", "FR", "RL", "RR"]
JTS = ["hip", "thigh", "calf", "wheel"]
# torque limits (N·m): legs hip/thigh 60, calf 90; wheels ±15 (from the FSM gains/forcerange)
LIMIT = {"hip": 60.0, "thigh": 60.0, "calf": 90.0, "wheel": 15.0}


def find_font(bold=False, size=16):
    cands = [
        "/usr/share/fonts/opentype/noto/NotoSansCJK-%s.ttc" % ("Bold" if bold else "Regular"),
        "/usr/share/fonts/opentype/noto/NotoSerifCJK-%s.ttc" % ("Bold" if bold else "Regular"),
        "/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf" % ("-Bold" if bold else ""),
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ]
    for p in cands:
        if os.path.isfile(p):
            try:
                return ImageFont.truetype(p, size)
            except Exception:
                pass
    return ImageFont.load_default()


def tq_color(r):
    """ratio 0..1 -> green -> yellow -> red (RGB)."""
    r = max(0.0, min(1.0, float(r)))
    g = (40, 225, 90); y = (255, 220, 40); red = (255, 45, 45)
    if r < 0.5:
        t = r / 0.5
        c = [int(g[i] + (y[i] - g[i]) * t) for i in range(3)]
    else:
        t = (r - 0.5) / 0.5
        c = [int(y[i] + (red[i] - y[i]) * t) for i in range(3)]
    return tuple(c)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "videos", "new_unified_v454_k1012_torque.mp4"))
    ap.add_argument("--poster", default=os.path.join(ROOT, "videos", "new_unified_v454_k1012_torque_poster.png"))
    ap.add_argument("--test", type=int, default=0, help="render only N frames (no video) for quick check")
    ap.add_argument("--w", type=int, default=W)
    ap.add_argument("--h", type=int, default=H)
    args = ap.parse_args()
    Wd, Hd = args.w, args.h
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    os.makedirs(os.path.dirname(os.path.abspath(args.poster)), exist_ok=True)

    fsm = U.UnifiedFSM(lane="flat", model="v454")
    m = fsm.sim.model
    d = fsm.sim.data
    names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a) or "" for a in range(m.nu)]
    amap = {}
    for a, nm in enumerate(names):
        leg = next((L for L in LEGS if ("_" + L + "_") in ("_" + nm + "_") or nm.startswith(L + "_") or ("_" + L) in nm), None)
        jt = "wheel" if "_foot" in nm else next((j for j in JTS if j in nm), None)
        if leg and jt:
            amap[(leg, jt)] = a
    if len(amap) != 16:
        raise RuntimeError("actuator map incomplete: %s names=%s" % (sorted(amap), names))
    jidx = {}
    for (leg, jt), a in amap.items():
        jidx[(leg, jt)] = int(m.actuator_trnid[a, 0])

    renderer = mujoco.Renderer(m, Hd, Wd)
    scene = mujoco.MjvScene(m, maxgeom=2000)
    fovy = math.radians(float(m.vis.global_.fovy))
    th = math.tan(fovy / 2.0)
    aspect = Wd / Hd

    f_bold24 = find_font(True, 24)
    f_bold20 = find_font(True, 20)
    f_reg16 = find_font(False, 16)
    f_reg14 = find_font(False, 14)
    f_bold15 = find_font(True, 15)
    f_bold13 = find_font(True, 13)

    # ---------------- timeline: list of (caption, stick, n_ticks, special)
    plan = []
    if fsm.slow:
        fsm.handle_key("z")
    fsm.reset_lane("flat"); fsm.request("v454")
    plan.append(("① v454 平地：满 W 前进（不限速：cmd 1.20 → vx≈1.00 m/s）", (1.2, 0, 0), 100, None))
    plan.append(("② v454 平地：W + 右转（0.80, 0, +0.50）", (0.8, 0, 0.5), 50, None))
    plan.append(("③ 松杆：v454 零杆停车/保持", (0, 0, 0), 30, None))
    plan.append(("④ 上 lab 楼梯：z 慢速×0.5（满W→vx 0.60）→ 到顶松杆 → 8 站定", (1.2, 0, 0), 215, "lab"))
    plan.append(("④ 到顶松杆：零杆停车 → 8 FACTORY_STAND", (0, 0, 0), 60, "stand"))
    plan.append(("④ FACTORY_STAND 站定（lab 平台）", (0, 0, 0), 80, "hold"))
    total = sum(p[2] for p in plan)
    if args.test:
        total = min(total, args.test)
    print("[video] plan total ticks=%d (%.1f s @%d fps), W=%d H=%d" % (total, total / FPS, FPS, Wd, Hd), flush=True)

    writer = None
    if not args.test:
        import imageio_ffmpeg
        writer = imageio_ffmpeg.write_frames(args.out, (Wd, Hd), fps=FPS, codec="libx264", pix_fmt_in="rgb24",
                                             pix_fmt_out="yuv420p", quality=8, macro_block_size=16,
                                             output_params=["-movflags", "+faststart"])
        writer.send(None)

    yaw_s = None
    tick = 0
    poster_tick = None
    first_frame = None
    t0 = time.time()
    hist_tau = []
    max_tau_seen = 0.0
    toc = 0
    for (cap, stick, n, special) in plan:
        if tick >= total:
            break
        if special == "lab":
            if not fsm.slow:
                fsm.handle_key("z")
            fsm.reset_lane("lab"); fsm.request("v454"); yaw_s = None
        for _ in range(n):
            if tick >= total:
                break
            if special == "stand" and toc == 0:
                fsm.request("FACTORY_STAND")
            if special == "hold" and toc == 0:
                pass
            tel = fsm.step(np.asarray(stick, float))
            tau = np.asarray(d.actuator_force, float).copy()
            absr = {k: abs(float(tau[a])) / LIMIT[k[1]] for k, a in amap.items()}
            hist_tau.append(tau.copy())
            max_tau_seen = max(max_tau_seen, float(np.max(np.abs(tau))))
            # camera chase (same as GUI)
            base = fsm.sim.root_xyz()
            cs = U.chase_camera_state(base, fsm.sim.yaw(), yaw_s, 0.02)
            yaw_s = cs["yaw_s"]
            cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            cam.azimuth = cs["azimuth"]; cam.elevation = cs["elevation"]; cam.distance = cs["distance"]
            cam.lookat[:] = cs["lookat"]
            renderer.update_scene(d, camera=cam)
            img = Image.fromarray(renderer.render()).convert("RGBA")
            mujoco.mjv_updateCamera(m, d, cam, scene)
            cc = scene.camera[0]

            def proj(pt):
                rel = np.asarray(pt, float) - np.asarray(cc.pos, float)
                dep = float(np.dot(rel, np.asarray(cc.forward, float)))
                right = np.cross(np.asarray(cc.forward, float), np.asarray(cc.up, float))
                x = float(np.dot(rel, right)) / max(dep, 1e-6) / (th * aspect)
                y = float(np.dot(rel, np.asarray(cc.up, float))) / max(dep, 1e-6) / th
                return ((x + 1) * 0.5 * Wd, (1 - y) * 0.5 * Hd, dep)

            ov = Image.new("RGBA", (Wd, Hd), (0, 0, 0, 0))
            dr = ImageDraw.Draw(ov)
            pts = {}
            for leg in LEGS:
                pts[leg] = {}
                for jt in JTS:
                    pts[leg][jt] = proj(d.xanchor[jidx[(leg, jt)]])
            # bones (colored by child-joint torque ratio)
            for leg in LEGS:
                for (a_j, b_j) in (("hip", "thigh"), ("thigh", "calf"), ("calf", "wheel")):
                    x1, y1, _ = pts[leg][a_j]; x2, y2, _ = pts[leg][b_j]
                    col = tq_color(absr[(leg, "hip" if a_j == "hip" else b_j)])
                    dr.line([(x1, y1), (x2, y2)], fill=col + (225,), width=7)
            # joint discs colored by |tau|/limit
            for leg in LEGS:
                for jt in JTS:
                    x, y, dep = pts[leg][jt]
                    if dep <= 0.05 or x < -50 or x > Wd + 50 or y < -50 or y > Hd + 50:
                        continue
                    r = 11 if jt != "wheel" else 12
                    dr.ellipse([x - r, y - r, x + r, y + r], fill=tq_color(absr[(leg, jt)]) + (245,), outline=(0, 0, 0, 255), width=2)
                    dr.ellipse([x - 2, y - 2, x + 2, y + 2], fill=(255, 255, 255, 230))
            img = Image.alpha_composite(img, ov)
            dr = ImageDraw.Draw(img)

            # top-left title
            dr.rectangle([14, 12, 14 + 820, 12 + 66], fill=(0, 0, 0, 165))
            dr.text((24, 18), "unified_fsm · v454 · K1012 m120 (deploy policy.onnx f4e580e7…) · 关节力矩 |τ| 颜色", font=f_bold20, fill=(255, 255, 255, 255))
            cmd = tel.get("cmd", [0, 0, 0])
            dr.text((24, 48), "%s  |  model=%s  slow=%s  cmd=(%+.2f,%+.2f,%+.2f)  t=%.2f s  |  颜色：绿<低 → 黄 → 红<高（|τ|/limit）" % (
                tel["state"], tel["model"], "ON" if fsm.slow else "OFF", cmd[0], cmd[1], cmd[2], fsm.t), font=f_reg16, fill=(230, 235, 240, 255))

            # caption (section) at top-center
            cb = dr.textbbox((0, 0), cap, font=f_bold20)
            cw = cb[2] - cb[0]
            dr.rectangle([max(10, (Wd - cw) // 2 - 16), 92, min(Wd - 10, (Wd + cw) // 2 + 16), 126], fill=(15, 15, 20, 190))
            dr.text(((Wd - cw) // 2, 95), cap, font=f_bold20, fill=(255, 228, 120, 255))

            # colourbar top-right
            bx, by, bw, bh = Wd - 356, 200, 330, 16
            dr.rectangle([bx - 10, by - 52, bx + bw + 10, by + 56], fill=(0, 0, 0, 165))
            dr.text((bx, by - 46), "关节力矩 |τ| / 限幅：绿→黄→红", font=f_bold15, fill=(255, 255, 255, 255))
            for i in range(bw):
                dr.line([(bx + i, by), (bx + i, by + bh)], fill=tq_color(i / (bw - 1)) + (255,))
            dr.rectangle([bx, by, bx + bw, by + bh], outline=(255, 255, 255, 255), width=1)
            dr.text((bx, by + 20), "0", font=f_reg14, fill=(255, 255, 255, 255))
            dr.text((bx + bw // 2 - 8, by + 20), "0.5", font=f_reg14, fill=(255, 255, 255, 255))
            dr.text((bx + bw - 42, by + 20), "1.0×limit", font=f_reg14, fill=(255, 255, 255, 255))
            dr.text((bx, by + 38), "limit: hip/thigh 60 · calf 90 · wheel 15 N·m", font=f_reg14, fill=(220, 225, 235, 255))

            # bottom-left torque table (numeric + colors)
            px, py = 14, Hd - 184
            dr.rectangle([px, py, px + 566, py + 174], fill=(0, 0, 0, 175))
            dr.text((px + 10, py + 5), "关节力矩 τ (N·m)   [cell/bar colour = |τ|/limit]", font=f_bold15, fill=(255, 255, 255, 255))
            hx = px + 44
            for c, jt in enumerate(JTS):
                dr.text((hx + c * 123 + 34, py + 26), jt, font=f_bold13, fill=(210, 220, 235, 255))
            for r, leg in enumerate(LEGS):
                yy = py + 46 + r * 27
                dr.text((px + 10, yy + 3), leg, font=f_bold15, fill=(255, 255, 255, 255))
                for c, jt in enumerate(JTS):
                    a = amap[(leg, jt)]
                    v = float(tau[a]); ratio = abs(v) / LIMIT[jt]
                    xx = hx + c * 123
                    dr.rectangle([xx, yy, xx + 117, yy + 23], fill=tq_color(ratio) + (230,), outline=(20, 20, 20, 255), width=1)
                    dr.text((xx + 6, yy + 3), "%+6.1f" % v, font=f_bold15, fill=(0, 0, 0, 255))
            dr.text((px + 10, py + 154), "v454 = K1012 m120 合一；limit = 执行器力限幅 (N·m)", font=f_reg14, fill=(210, 220, 235, 255))

            frame = np.asarray(img.convert("RGB"), dtype=np.uint8)
            if first_frame is None:
                first_frame = frame.copy()
            if poster_tick is None and special == "lab" and 140 <= toc <= 180:
                poster_tick = tick
                Image.fromarray(frame).save(args.poster)
                print("[video] poster saved at tick %d (lab climb, t=%.2f s)" % (tick, fsm.t), flush=True)
            if writer is not None:
                writer.send(frame.tobytes())
            tick += 1
            toc += 1

    if writer is not None:
        writer.close()
    renderer.close()
    print("[video] done ticks=%d in %.1fs -> %s | max|tau|=%.1f N·m | poster=%s" % (tick, time.time() - t0, args.out, max_tau_seen, args.poster), flush=True)


if __name__ == "__main__":
    main()
