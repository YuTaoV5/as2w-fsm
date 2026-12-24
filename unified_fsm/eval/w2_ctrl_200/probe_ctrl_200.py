import sys, math, numpy as np
sys.path.insert(0, '/home/robot/unified_fsm'); sys.path.insert(0, '/home/robot/unified_fsm/env')
import unified_fsm as U
import world as W

def flat(name, stick, T=3.0):
    f = U.UnifiedFSM(lane='flat', model='ctrl_200')
    f.request('ctrl_200')
    p0 = f.sim.root_xyz().copy(); y0 = f._yaw(); ups = []; vs = []
    for _ in range(int(T / 0.02)):
        tel = f.step(stick); ups.append(tel['upright']); vs.append(tel['vx'])
    p = f.sim.root_xyz(); dyaw = math.atan2(math.sin(f._yaw() - y0), math.cos(f._yaw() - y0))
    print("CTRL_200 flat %-8s stick=%s T=%.1f -> dx=%+.2f dy=%+.2f dyaw=%+.2f vx_med=%+.2f state=%s up_min=%.2f cmd=%s" % (
        name, stick, T, p[0] - p0[0], p[1] - p0[1], dyaw, float(np.median(vs)), f.state, min(ups), f.last_cmd[:3]), flush=True)
    return f

def stair(lane, vx, drive, slow=False):
    f = U.UnifiedFSM(lane=lane, model='ctrl_200')
    if slow: f.handle_key('z')
    f.request('ctrl_200')
    ups = []; p0 = f.sim.root_xyz().copy()
    for _ in range(int(drive / 0.02)):
        ups.append(f.step((vx, 0, 0))['upright'])
    p1 = f.sim.root_xyz().copy()
    f.request('FACTORY_STAND')
    for _ in range(int(2.6 / 0.02)):
        ups.append(f.step((0, 0, 0))['upright'])
    e = f.telemetry(); top = W.TOPS[lane]
    xok = (top.get('x_min') is None) or (e['x'] > top['x_min'])
    yok = abs(e['y'] - top['yc']) < top['half']
    zok = e['z'] > (top['top_h'] + 0.25)
    onp = xok and yok and zok
    print("CTRL_200 stair %-7s vx=%.2f slow=%s drive=%.1f -> state=%s end=(%+.2f,%+.2f,%.2f) onplat=%s x_ok=%s y_ok=%s z_ok=%s up_min=%.2f up_end=%.2f top=%.2f" % (
        lane, vx, slow, drive, f.state, e['x'], e['y'], e['z'], onp, xok, yok, zok, min(ups), e['upright'], top['top_h']), flush=True)
    return f

if __name__ == '__main__':
    flat('straight', (0.3, 0, 0), 3.0)
    flat('straight', (1.2, 0, 0), 3.0)
    flat('reverse', (-0.3, 0, 0), 3.0)
    flat('strafe', (0, 0.3, 0), 3.0)
    flat('turn', (0, 0, 0.4), 2.0)
    flat('zero', (0, 0, 0), 2.0)
    for lane, drive in (('lab', 4.7), ('long', 6.1)):
        for vx in (1.2, 0.6):
            stair(lane, vx, drive)
    stair('wide', 0.6, 9.0)
    stair('stones', 0.6, 6.5)
    stair('flightB', 0.6, 8.0)
    stair('flightC', 0.6, 8.0)


