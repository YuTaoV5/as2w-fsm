"""Test: does old v449 unified model run on the F160-native plant (F160 robot.xml + 5ms implicitfast/elliptic)?"""
import sys, os
sys.path.insert(0, "/home/robot/unified_fsm"); sys.path.insert(0, "/home/robot/unified_fsm/env")
import numpy as np, onnxruntime as ort
import unified_fsm as U
import harness_mj as H
from world import LANES

STAND = np.array([-0.15, 0.60, -1.20, 0.15, 0.60, -1.20, -0.15, 0.60, -1.20, 0.15, 0.60, -1.20, 0.0, 0.0, 0.0, 0.0])
RATIO = np.array([0.5, 1.0, 1.0] * 4 + [0.5] * 4)


def load_v449(path):
    so = ort.SessionOptions(); so.intra_op_num_threads = 1; so.inter_op_num_threads = 1
    sess = ort.InferenceSession(path, sess_options=so, providers=["CPUExecutionProvider"])
    ins = [i.name for i in sess.get_inputs()]; outs = [o.name for o in sess.get_outputs()]
    on = "obs" if "obs" in ins else ins[0]; mn = "memory" if "memory" in ins else ins[1]
    an = "action" if "action" in outs else outs[0]; nn = "next_memory" if "next_memory" in outs else outs[1]
    print("v449 IO inputs=%s outputs=%s" % (ins, outs), flush=True)

    def run(obs, mem):
        r = sess.run([an, nn], {on: np.asarray(obs, np.float32), mn: np.asarray(mem, np.float32)})
        return np.asarray(r[0], np.float32)[0], np.asarray(r[1], np.float32)[0]
    return run


def run_cmd(run, cmd, secs=3.0, init_yaw=0.0, heading_assist=False):
    fsm = U.F160UnifiedFSM(lane="flat")
    sim = fsm.sim
    sim.reset(x=LANES["flat"]["x0"], y=LANES["flat"]["y"], z=H.RESET_Z, yaw=init_yaw)
    d = sim.data; d.ctrl[:] = 0; d.qacc[:] = 0; d.qacc_warmstart[:] = 0; d.time = 0; H.mj.mj_forward(sim.model, d)
    # gains: legs kp55/kd2, wheels kd1
    for n in H.LEGS:
        aid = sim.aid[n]; sim.model.actuator_gainprm[aid, 0] = 55.0; sim.model.actuator_biasprm[aid, 1] = -55.0; sim.model.actuator_biasprm[aid, 2] = -2.0
    for n in H.WHEELS:
        aid = sim.aid[n]; sim.model.actuator_gainprm[aid, 0] = 1.0; sim.model.actuator_biasprm[aid, 1] = 0.0; sim.model.actuator_biasprm[aid, 2] = -1.0
    hist = None; memory = np.zeros(4, np.float32); last_raw = np.zeros(16, np.float32); shaped = np.zeros(3)
    heading_ref = init_yaw
    ACC = (4.0, 3.0, 6.0); DEC = (5.0, 3.0, 6.0)
    ups = []; vs = []; yaws = []
    for k in range(int(round(secs / 0.02))):
        goal = np.asarray(cmd, float)
        for i in range(3):
            delta = goal[i] - shaped[i]; speeding = (shaped[i] * goal[i] >= 0 and abs(goal[i]) > abs(shaped[i]))
            rate = ACC[i] if speeding else DEC[i]
            shaped[i] += float(np.clip(delta, -rate * 0.02, rate * 0.02))
        parts = sim.parts(); gyro, grav, dof, dq = parts
        q = sim.get_q(); dq16 = sim.get_dq()
        qrel = q - STAND; qrel[12:] = 0.0
        fcmd = shaped.copy()
        if heading_assist and shaped[0] > 0.17:
            err = heading_ref - sim.yaw()
            fcmd[2] += float(np.clip(4.0 * err, -0.25, 0.25))
        frame = np.concatenate([gyro * 0.25, grav, fcmd, qrel, dq16 * 0.05, last_raw]).astype(np.float32)
        if hist is None:
            hist = [frame.copy() for _ in range(6)]
        else:
            hist = [frame.copy()] + hist[:5]
        obs = np.concatenate(hist)
        raw, memory = run(obs[None, :], memory[None, :])
        raw = np.asarray(raw, np.float32).reshape(-1)[:16]; last_raw = raw
        scaled = np.clip(raw * RATIO.astype(np.float32), -100.0, 100.0)
        leg = STAND[:12] + 0.25 * scaled[:12]; wheel = 10.0 * scaled[12:]
        leg_t = STAND.copy(); leg_t[:12] = leg; wheel_t = np.zeros(16); wheel_t[12:] = wheel
        sim.apply_targets(leg_t, wheel_t); sim.step(4)
        ups.append(float(-sim.parts()[1][2])); vs.append(sim.vel_body()[0]); yaws.append(sim.yaw())
        heading_ref += 0.02 * float(shaped[2])
    p = sim.root_xyz()
    print("v449 cmd=(%+.2f,%+.2f,%+.2f) %.1fs -> dx=%+.2f dy=%+.2f dz=%+.2f | vx_med=%+.2f vy=%+.2f dyaw=%+.2f | up_min=%.2f up_end=%.2f" % (
        cmd[0], cmd[1], cmd[2], secs, p[0] - LANES["flat"]["x0"], p[1] - LANES["flat"]["y"], p[2] - H.RESET_Z,
        float(np.median(vs)), float(sim.vel_body()[1]), yaws[-1] - init_yaw, min(ups), ups[-1]), flush=True)


if __name__ == "__main__":
    run = load_v449("/home/robot/as2w_fsm/policies/v449.onnx")
    for cmd, secs in (((0.6, 0, 0), 3.0), ((1.0, 0, 0), 3.0), ((0.0, 0, 0), 3.0), ((-0.4, 0, 0), 3.0),
                      ((0.0, 0.3, 0), 3.0), ((0.0, 0, 0.5), 3.0), ((0.6, 0, 0.4), 3.0)):
        run_cmd(run, cmd, secs)
