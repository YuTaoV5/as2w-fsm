import ctypes as C
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, '/home/robot/unified_fsm'); sys.path.insert(0, '/home/robot/unified_fsm/env')
import mujoco
import unified_fsm as U, harness_mj as H

ROOT = Path('/home/robot/unified_fsm')
BASE_HPP = ROOT / 'getup.hpp'; CAPI = ROOT / 's8_capi.cpp'
S8LOW = np.array([-.785, -2., -2.7677] * 4); S8HI = np.array([.785, 3.492, -.8133] * 2 + [.785, 4.19, -.8133] * 2)
PH = ["CAPTURE", "FOLD", "BRACE", "CENTER", "RISE", "CONFIRM", "SOFTEN", "HOLD", "STOP", "ABSORB", "UNTANGLE"]


def make_variant(name, hold_kp=50., hold_kd=2., cap_init=None, frac=.58, cap_skip_ramp=False, kp_general=None):
    txt = BASE_HPP.read_text()
    txt = txt.replace('sat(u,.58*effort(j))', 'sat(u,%.4f*effort(j))' % frac)
    old = 'const double current_kp=phase==HOLD?50.:(phase==SOFTEN?200.-150.*a:200.);'
    new = 'const double current_kp=phase==HOLD?%.4f:(phase==SOFTEN?200.-(200.-%.4f)*a:200.);' % (hold_kp, hold_kp)
    assert old in txt; txt = txt.replace(old, new, 1)
    old2 = 'if(phase==HOLD||phase==SOFTEN){\n            double b=phase==HOLD?1:a;\n            c.kp-=150*b;c.kd-=3*b;\n        }'
    new2 = 'if(phase==HOLD||phase==SOFTEN){\n            double b=phase==HOLD?1:a;\n            c.kp-=(200.-%.4f)*b;c.kd-=(5.-%.4f)*b;\n        }' % (hold_kp, hold_kd)
    assert old2 in txt; txt = txt.replace(old2, new2, 1)
    if cap_init is not None:
        old3 = 'double initial=overlap?145.:(near_contact?100.:50.);\n            c.kp=initial+(200-initial)*b;c.kd=overlap?4.+b:(near_contact?3.5+1.5*b:2+3*b);'
        new3 = 'double initial=%.4f;\n            c.kp=initial;c.kd=%.4f;' % (cap_init, hold_kd)
        assert old3 in txt; txt = txt.replace(old3, new3, 1)
    d = Path('/tmp/s8var_' + name); d.mkdir(exist_ok=True)
    (d / 'getup.hpp').write_text(txt)
    (d / 's8_capi.cpp').write_text(CAPI.read_text().replace('#include "getup.hpp"', '#include "%s"' % (d / 'getup.hpp')))
    so = d / 'libs8.so'
    import subprocess
    subprocess.run(['g++', '-O2', '-std=c++17', '-shared', '-fPIC', '-o', str(so), str(d / 's8_capi.cpp')], check=True)
    return str(so)


class Ctrl:
    def __init__(self, so, hip=0.15):
        self.lib = C.CDLL(so)
        self.lib.s8_new.restype = C.c_void_p; self.lib.s8_new.argtypes = [C.c_double]
        self.lib.s8_free.argtypes = [C.c_void_p]
        self.lib.s8_tick.argtypes = [C.c_void_p] + [C.POINTER(C.c_double)] * 5 + [C.POINTER(C.c_double)] * 2 + [C.POINTER(C.c_int)] * 2
        self.lib.s8_torque.restype = C.c_double; self.lib.s8_torque.argtypes = [C.c_void_p, C.c_int, C.c_double, C.c_double]
        self.h = self.lib.s8_new(hip)
        self.target = np.zeros(16); self.kp = 200.0; self.kd = 5.0; self.phase = 0; self.retry = 0

    def tick(self, q, dq, g, w):
        q = np.ascontiguousarray(q, np.float64); dq = np.ascontiguousarray(dq, np.float64)
        g = np.ascontiguousarray(g, np.float64); w = np.ascontiguousarray(w, np.float64)
        tgt = np.zeros(16); kp = C.c_double(0); kd = C.c_double(0); ph = C.c_int(0); rt = C.c_int(0)
        self.lib.s8_tick(self.h, q.ctypes.data_as(C.POINTER(C.c_double)), dq.ctypes.data_as(C.POINTER(C.c_double)),
                         g.ctypes.data_as(C.POINTER(C.c_double)), w.ctypes.data_as(C.POINTER(C.c_double)),
                         tgt.ctypes.data_as(C.POINTER(C.c_double)), C.byref(kp), C.byref(kd), C.byref(ph), C.byref(rt))
        self.target = tgt; self.kp = kp.value; self.kd = kd.value; self.phase = ph.value; self.retry = rt.value
        return self

    def torques(self, q, dq):
        return np.array([self.lib.s8_torque(self.h, j, float(q[j]), float(dq[j])) for j in range(16)])

    def close(self):
        try: self.lib.s8_free(self.h)
        except Exception: pass


def set_plant(sim, mode):
    m = sim.model
    if mode == 'f160_800':
        m.opt.timestep = 1.0 / 800.0; m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        m.opt.cone = int(mujoco.mjtCone.mjCONE_ELLIPTIC); m.opt.impratio = 10.0
    elif mode == 'f160_200':
        m.opt.timestep = 0.005; m.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        m.opt.cone = int(mujoco.mjtCone.mjCONE_ELLIPTIC); m.opt.impratio = 10.0
    elif mode == 's8_800':
        m.opt.timestep = 1.0 / 800.0; m.opt.integrator = 0; m.opt.cone = 0; m.opt.impratio = 1.0
        m.dof_armature[:] = 0.0; m.dof_frictionloss[:] = 0.0
    m.actuator_gainprm[:, 0] = 0.0; m.actuator_biasprm[:, 1] = 0.0; m.actuator_biasprm[:, 2] = 0.0


def run(so, sim, qpos0, qvel0, mode='f160_800', max_s=30.0, stand_kp=200., verbose=False):
    d = sim.data; m = sim.model
    d.qpos[:] = qpos0; d.qvel[:] = qvel0; d.ctrl[:] = 0.0; d.qfrc_applied[:] = 0.0; d.qacc_warmstart[:] = 0.0
    set_plant(sim, mode)
    mujoco.mj_forward(m, d)
    c = Ctrl(so); dadr = [sim.joint_dadr[n] for n in H.ACTION_ORDER]
    nsub = max(1, int(round(0.02 / float(m.opt.timestep))))
    phases = [(0.0, PH[c.phase])]; last = -1; hold_ok = 0.0; up_min = 1.0; zmin = 9.0; stopped = False; t = 0.0
    for it in range(int(max_s / 0.02)):
        gyro, grav, _, _ = sim.parts()
        q = sim.get_q(); dq = sim.get_dq(); qs = q.copy(); qs[:12] = np.clip(qs[:12], S8LOW, S8HI)
        c.tick(qs, dq, grav, gyro)
        if c.phase != last:
            phases.append((round(t, 2), PH[c.phase])); last = c.phase
        for _ in range(nsub):
            q = sim.get_q(); dq = sim.get_dq(); qs = q.copy(); qs[:12] = np.clip(qs[:12], S8LOW, S8HI)
            tau = c.torques(qs, dq)
            d.qfrc_applied[:] = 0.0
            d.qfrc_applied[dadr] = tau
            mujoco.mj_step(m, d)
            for n in H.WHEELS:
                qa = sim.joint_qadr[n]; qv = d.qpos[qa]
                if abs(qv) > 2 * np.pi: d.qpos[qa] = qv - 2 * np.pi * np.sign(qv)
        t += 0.02
        up = -float(sim.parts()[1][2]); z = float(sim.root_xyz()[2])
        up_min = min(up_min, up); zmin = min(zmin, z)
        q = sim.get_q()
        stand = np.array([-.15, .6, -1.2, .15, .6, -1.2, -.15, .6, -1.2, .15, .6, -1.2])
        dev = float(np.max(np.abs(q[:12] - stand)))
        if c.phase == 7:  # HOLD
            if up > 0.96 and dev < 0.30 and z > 0.365: hold_ok += 0.02
            else: hold_ok = 0.0
            if hold_ok >= 2.0:
                c.close(); return dict(ok=True, phases=phases, up_min=round(up_min, 3), z=round(z, 3), zmin=round(zmin, 3), t=round(t, 2), retry=c.retry, end='HOLD2s')
        elif c.phase == 8:
            stopped = True
            c.close(); return dict(ok=False, phases=phases, up_min=round(up_min, 3), z=round(z, 3), zmin=round(zmin, 3), t=round(t, 2), retry=c.retry, end='STOP')
    c.close()
    return dict(ok=False, phases=phases, up_min=round(up_min, 3), z=round(z, 3), zmin=round(zmin, 3), t=round(t, 2), retry=c.retry, end=PH[c.phase])


def main():
    # collect READY & PASSIVE states from new FSM F160 world
    f = U.UnifiedFSM(lane='flat', model='v454')
    qpos_ready = f.sim.data.qpos.copy(); qvel_ready = f.sim.data.qvel.copy()
    f.handle_key('0')
    for _ in range(int(2.2 / 0.02)): f.step((0, 0, 0))
    qpos_passive = f.sim.data.qpos.copy(); qvel_passive = f.sim.data.qvel.copy()
    print('READY z', round(float(qpos_ready[2]), 3), 'PASSIVE z', round(float(qpos_passive[2]), 3), 'q', np.round(f.sim.get_q(), 2).tolist(), flush=True)
    variants = {
        'v0_base': dict(),
        'v1_stiffhold': dict(hold_kp=200., hold_kd=4., cap_init=200.),
        'v2_stiffhold_frac08': dict(hold_kp=200., hold_kd=4., cap_init=200., frac=.80),
        'v3_stiffhold_frac10': dict(hold_kp=200., hold_kd=4., cap_init=200., frac=1.00),
    }
    import argparse
    ap = argparse.ArgumentParser(); ap.add_argument('--modes', default='f160_800'); ap.add_argument('--variants', default=','.join(variants)); ap.add_argument('--seeds', default='ready,passive')
    args = ap.parse_args()
    for mode in args.modes.split(','):
        for vn in args.variants.split(','):
            so = make_variant(vn + '_' + mode, **variants[vn])
            for seed in args.seeds.split(','):
                qp, qv = (qpos_ready, qvel_ready) if seed == 'ready' else (qpos_passive, qvel_passive)
                r = run(so, f.sim, qp, qv, mode=mode)
                print('RESULT %-6s %-22s %-8s ok=%s end=%s t=%s retry=%s up_min=%s z=%s zmin=%s phases=%s' % (
                    mode, vn, seed, r['ok'], r['end'], r['t'], r['retry'], r['up_min'], r['z'], r['zmin'],
                    '>'.join(p[1] for p in r['phases'])[:150]), flush=True)


if __name__ == '__main__':
    main()
