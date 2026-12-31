#!/usr/bin/env python3
"""AS2-W FSM03. No command or ownership change without matching release evidence.
--check is a read-only preflight. Only the writer thread owns DDS endpoints.
The policy thread has a one-item mailbox. X and invalid feedback are hard stops.
Normal finish requires a qualified stand, measured down trajectory and rest.
"""
import ctypes as ct
import gc
import json
import os
import struct
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import numpy as np

from check_dds import mapped, init
from handover import check_assets, encode
from policy import Frame, Plan, SLOTS, stand
from pose import Pose, tables, STAND, PRONE
from damping import audit, require
from sdk_read import state_crc
from cadence import AsyncTrace, Feedback, Schedule, Processor, Job, Worker, MS, AGE, TTL, GYRO_MAX, veto_first_target
from release_check import require_motion_release, VERSION, sha
from hg_command import to_cdr
from stream import decode_cdr
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_, LowCmd_
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_ as blank_cmd
from unitree_sdk2py.utils.crc import CRC
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
from cyclonedds.domain import DomainParticipant
from cyclonedds.topic import Topic
from cyclonedds.sub import DataReader, ddspy_take
from cyclonedds.pub import DataWriter, ddspy_write
from cyclonedds.qos import Qos, Policy

SLOT = 2 * MS
DEADLINE = 16_000 * MS
FSM_MAX = 600_000 * MS
UP = HERE / 'assets' / 'stand_trajectory_official.csv'
MAP = HERE / 'assets' / 'unitree58_measured.map'

clock = time.monotonic_ns
logfh = None
rc_stats = {'valid': 0, 'zero': 0}


async_log = None

def emit(row):
    line = json.dumps(row, allow_nan=False)
    if logfh is not None:
        logfh.write(line + '\n')
        logfh.flush()
    print(line, flush=True)

def trace(event, **values):
    item = dict(event=event, ns=clock(), **values)
    if async_log is None:
        emit(item)
    else:
        async_log.send(item)

def until(ns):
    while True:
        left = ns - clock()
        if left <= 0:
            return
        time.sleep(left / 1e9)


class Hold(Exception):
    pass


def must(ok, reason):
    if not ok:
        raise RuntimeError(reason)


# ---- DDS helpers, same shape as r07 trial.py (real-hardware proven) --------
lib = None


def endpoints(obj, write=False):
    fn = lib.dds_get_matched_subscriptions if write else lib.dds_get_matched_publications
    handles = (ct.c_uint64 * 32)()
    n = fn(obj._ref, handles, 32)
    require(0 <= n <= 32, 'DDS discovery')
    return set(handles[:n])


def take(reader):
    batch = ddspy_take(reader._ref, 32)
    require(isinstance(batch, list) and all(info.valid_data for raw, info in batch),
            'DDS invalid sample')
    return batch


def checkmode(rpc):
    rc, m = rpc.CheckMode()
    require(rc == 0 and isinstance(m, dict) and isinstance(m.get('name'), str),
            'CheckMode reply')
    return m['name'], str(m.get('form'))


def snapshot(s, neutral=True):
    """Validate one HG LowState and return raw-order pose data + policy Frame.

    neutral=True is the pose/check gate: the remote must be 0x5551 neutral or
    all-zero (no remote frame).  neutral=False is for the full FSM: key and
    stick values are legitimate inputs there and are decoded by handover.py.
    """
    require(s.mode_machine == 2 and s.mode_pr == 0, 'AS2-W HG')
    require(len(s.motor_state) == 35 and len(s.wireless_remote) == 40, 'HG size')
    rawrc = bytes(s.wireless_remote)
    if neutral and rawrc == bytes(40):
        # Field observation 2026-12-30 18:44: the HG wireless_remote block was
        # entirely zero for >15 s.  Per r04: all-zero is NOT evidence of a live
        # neutral remote.  This timed session does not use the remote for
        # control and treats all-zero as "no remote frame available"; the
        # independent physical e-stop is the only stop.  Counted separately.
        rc_stats['zero'] += 1
    elif neutral:
        h, keys, *axes = struct.unpack_from('<2sH5f', rawrc)
        require(h == b'\x55\x51' and keys == 0 and all(abs(a) <= .05 for a in axes),
                'remote not neutral or key pressed')
        rc_stats['valid'] += 1
    ms = s.motor_state[:16]
    require(all(m.motorstate == 0 for m in ms), 'motor fault')
    require(all(m.mode in (0, 1) for m in ms), 'motor mode')
    q_raw = [m.q for m in ms]
    dq_raw = [m.dq for m in ms]
    require(max(abs(v) for v in q_raw) < 1e6, 'state position')
    q_pol = [ms[int(i)].q for i in SLOTS]
    dq_pol = [ms[int(i)].dq for i in SLOTS]
    x = Frame(q_pol, dq_pol, list(s.imu_state.quaternion), list(s.imu_state.gyroscope))
    require(max(abs(v) for v in x.gyro) < GYRO_MAX, 'gyro invalid')
    n = sum(1 for m in ms if m.mode == 1)
    return q_raw, dq_raw, x, n


class Watch:
    """One LowState reader with CRC, source identity, clock and backlog checks."""

    def __init__(self, reader):
        self.reader = reader
        self.crc = CRC()
        self.source = endpoints(reader)
        require(len(self.source) == 1, 'LowState source')
        take(reader)
        self.last = None
        self.stamp = None
        self.ref = None
        self.origin = None
        self.count = 0
        self.maxgap = 0
        self.new = []
        self.poll_begin = self.poll_end = self.checked = self.last_rx = None
        self.batch = self.empty = 0
        self.backlog = self.poll_interval = 0

    def metrics(self, now):
        def elapsed(t):
            return None if t is None else round((now-t)/MS,3)
        return dict(state_age_ms=elapsed(self.stamp), last_rx_ms=elapsed(self.last_rx),
                    poll_start_ms=elapsed(self.poll_begin), poll_interval_ms=self.poll_interval/MS,
                    read_ms=None if self.poll_end is None else (self.poll_end-self.poll_begin)/MS,
                    decode_ms=None if self.checked is None else (self.checked-self.poll_end)/MS,
                    rx_batch=self.batch, empty_polls=self.empty,
                    relative_backlog_ms=self.backlog/MS, max_tick_gap_ms=self.maxgap/MS)

    def receive(self, allow_gap=False):
        start = clock()
        if self.poll_begin is not None:self.poll_interval=start-self.poll_begin
        self.poll_begin, self.poll_end, self.checked = start, None, None
        self.batch = None
        require(endpoints(self.reader) == self.source, 'state owner changed')
        self.new = []
        batch = take(self.reader)
        self.poll_end = now = clock()
        self.batch = len(batch)
        self.empty = 0 if batch else self.empty+1
        if batch:self.last_rx=now
        # No late read can hide the preceding interval, even with a full queue.
        if self.stamp is not None and not allow_gap:
            require(0 <= now - self.stamp < AGE, 'state progress timeout')
        require(0 <= now-start < AGE, 'state read timeout')
        for raw, info in batch:
            require(info.publication_handle in self.source, 'state writer')
            src = info.source_timestamp
            require(src > 0 and (self.ref is None or src >= self.ref), 'source clock')
            self.ref = src
            self.origin = min(now - src, self.origin) if self.origin is not None else now - src
            self.backlog = now - src - self.origin
            require(self.backlog < AGE, 'DDS backlog')
            s = decode_cdr(raw)
            require(state_crc(s, self.crc) == s.crc, 'state CRC')
            if self.last is not None:
                diff = (s.tick - self.last.tick) & 0xffffffff
                require(diff < 0x80000000, 'state tick regression')
                if diff:
                    self.maxgap = max(self.maxgap, now - self.stamp)
                    self.stamp = now
            else:
                self.stamp = now
            self.last = s
            self.new.append(s)
            self.count += 1
        self.checked = clock()
        if self.stamp is not None and not allow_gap:
            require(self.checked-self.stamp < AGE,
                    'state processing timeout batch=%d dt=%.2fms read=%.2fms' % (
                        len(batch), (self.checked-self.stamp)/MS,
                        (self.poll_end-self.poll_begin)/MS))
        return self.last


def damp_plan(q_policy, kd, crc):
    """kd-only command: kp = 0 on all 16 axes, q referenced but not servoed."""
    target = np.r_[np.asarray(q_policy[:12], dtype=float), np.zeros(4)]
    plan = Plan(target, np.zeros(16), np.full(16, float(kd)))
    pkt = encode(plan, None, 2, crc)
    require(crc.Crc(pkt) == pkt.crc, 'damp CRC')
    return pkt


def stand_plan(target_raw, crc):
    """r08 Pose target (raw DDS leg order) -> 200/4 leg PD, wheel kd .5."""
    tp = np.asarray(target_raw, dtype=float)[SLOTS[:12]]
    plan = stand(tp, 200., 4., .5)
    pkt = encode(plan, None, 2, crc)
    require(crc.Crc(pkt) == pkt.crc, 'stand CRC')
    return pkt


def preflight():
    """Verify pinned assets and the live ownership state; open readers only."""
    print(audit(MAP), flush=True)
    check_assets()
    trace('ASSETS_OK')
    lib = ct.CDLL(mapped())
    for fn in (lib.dds_get_matched_publications, lib.dds_get_matched_subscriptions):
        fn.argtypes = [ct.c_int32, ct.POINTER(ct.c_uint64), ct.c_size_t]
        fn.restype = ct.c_int32
    return lib


def read_only_check():
    """--check: no writer is created; only reads state and CheckMode."""
    global lib
    lib = preflight()
    init(False)
    dp = DomainParticipant(0)
    rx = DataReader(dp, Topic(dp, 'rt/lowstate', LowState_),
                    qos=Qos(Policy.History.KeepLast(16)))
    cmd = DataReader(dp, Topic(dp, 'rt/lowcmd', LowCmd_))
    rpc = MotionSwitcherClient()
    rpc.SetTimeout(3.)
    rpc.Init()
    time.sleep(0.9)
    md = checkmode(rpc)
    trace('CHECK_MODE', mode=md, lowcmd_writers=len(endpoints(cmd)),
          lowstate_sources=len(endpoints(rx)))
    w = Watch(rx)
    t = clock()
    src = w.source
    while clock() - t < 800 * MS:
        w.receive()
    s = w.last
    require(s is not None, 'no LowState')
    q_raw, dq_raw, x, n = snapshot(s)
    up = float(x.up)
    err = max(abs(a - b) for a, b in zip(q_raw, PRONE))
    trace('CHECK_STATE', frames=w.count, enabled=n, upright=round(up, 5),
          prone_max_err=round(err, 4), q=[round(v, 3) for v in q_raw[:12]],
          gyro_max=round(float(max(abs(v) for v in x.gyro)), 4),
          dq12=round(float(max(abs(v) for v in dq_raw[:12])), 4),
          dq_wheel=round(float(max(abs(v) for v in dq_raw[12:])), 4),
          mode_after=checkmode(rpc))
    ok = (md == ('', '1') and len(endpoints(cmd)) == 0 and n == 0 and up > .92
          and err < .2 and max(abs(v) for v in x.gyro) < 2.
          and max(abs(v) for v in dq_raw[:12]) < 7.
          and max(abs(v) for v in dq_raw[12:]) < 6.)
    trace('CHECK_READY' if ok else 'CHECK_NOT_READY', ok=bool(ok))
    return 0 if ok else 3


def run_pose():
    global lib, logfh
    require_motion_release(HERE,'pose')
    logfh = open(HERE / ('trace-' + str(os.getpid()) + '.jsonl'), 'x')
    lib = preflight()
    init(False)
    dp = DomainParticipant(0)
    rx = DataReader(dp, Topic(dp, 'rt/lowstate', LowState_),
                    qos=Qos(Policy.History.KeepLast(16)))
    ctopic = Topic(dp, 'rt/lowcmd', LowCmd_)
    cmd = DataReader(dp, ctopic)
    rpc = MotionSwitcherClient()
    rpc.SetTimeout(3.)
    rpc.Init()
    time.sleep(1.0)

    before = checkmode(rpc)
    trace('PREFLIGHT', mode=before, lowcmd_writers=len(endpoints(cmd)),
          lowstate_sources=len(endpoints(rx)))
    require(before == ('', '1'), 'requires released empty mode')
    require(len(endpoints(cmd)) == 0, 'LowCmd writer already exists')
    require(len(endpoints(rx)) == 1, 'LowState source count')

    w = Watch(rx)
    t = clock()
    n0 = w.count
    while clock() - t < 600 * MS:
        s = w.receive()
        if s is not None:
            snapshot(s)
        require(len(endpoints(cmd)) == 0, 'writer appeared during read-only verify')
    require(w.count - n0 > 250, 'too few states in read-only verify')
    require(checkmode(rpc) == before, 'mode changed during read-only verify')
    s = w.last
    q_raw, dq_raw, x, n = snapshot(s)
    require(n == 0, 'axes already enabled')
    require(float(x.up) > .92, 'not upright')
    require(max(abs(a - b) for a, b in zip(q_raw, PRONE)) < .2, 'not prone')
    require(max(abs(v) for v in x.gyro) < 2., 'gyro')
    require(max(abs(v) for v in dq_raw[:12]) < 7., 'leg speed')
    require(max(abs(v) for v in dq_raw[12:]) < 6., 'wheel speed')
    trace('RELEASED_OK', frames=w.count, upright=round(float(x.up), 5),
          enabled=n, q=[round(v, 3) for v in q_raw[:12]],
          rc_valid=rc_stats['valid'], rc_zero=rc_stats['zero'])
    require(clock() - w.stamp < AGE, 'stale before attach')

    # ---- attach the only writer -------------------------------------------
    gc.collect()
    gc.disable()
    tx = None
    sent = skipped = 0
    phase = 'ZERO'
    last_phase = None
    last_ms = None
    target = None
    pose = Pose(*tables(UP))
    crc = CRC()
    enabled_since = None
    ramp_start = None
    pose_t0 = None
    stats = dict(up_min=1.0, leg_dq_peak=0.0, wheel_dq_peak=0.0, gyro_peak=0.0)
    last_sent = None
    try:
        tx = DataWriter(dp, ctopic)
        t = clock()
        # No command has been written yet.  DataWriter setup/gc can take longer
        # than the 20 ms state-age gate; reacquire fresh feedback within the
        # bounded wait before the strict (allow_gap=False) control loop starts.
        while clock() - t < 1500 * MS:
            w.receive(allow_gap=True)
            if clock() - w.stamp < AGE and len(endpoints(cmd)) == 1 and len(endpoints(tx, True)) >= 1:
                break
            time.sleep(.001)
        own = endpoints(cmd)
        readers = endpoints(tx, True)
        require(len(own) == 1 and len(readers) >= 1, 'writer/subscriber not matched')
        require(not take(cmd), 'unexpected LowCmd before attach')
        trace('ATTACH', writers=1, readers=len(readers))
        # Absorb the one-off setup/trace latency with fresh feedback; from here
        # on every receive() is strict again (age gate, gap, echo, ownership).
        w.receive(allow_gap=True)
        require(clock() - w.stamp < AGE, 'stale before start')
        t_begin = clock()
        due = t_begin
        tele_next = t_begin

        def publish(packet, now):
            nonlocal last_sent
            wire = to_cdr(packet)
            require(w.stamp is not None and now - w.stamp < AGE, 'old state')
            require(endpoints(cmd) == own and endpoints(tx, True) == readers,
                    'DDS contention or receiver change')
            require(now - t_begin < DEADLINE, 'writer deadline')
            if last_sent is not None:
                require(now - last_sent < AGE, 'command gap')
            require(ddspy_write(tx._ref, wire) >= 0, 'DDS publish error')
            last_sent = now
            echo = take(cmd)
            require(len(echo) == 1 and echo[0][0] == wire
                    and echo[0][1].publication_handle in own, 'command echo')

        while True:
            until(due)
            now = clock()
            if now - due >= SLOT:
                skip = (now - due) // SLOT
                skipped += skip
                due += skip * SLOT
            due += SLOT

            w.receive()
            s = w.last
            require(s is not None, 'no state')
            q_raw, dq_raw, x, n = snapshot(s)
            now = clock()
            require(now - w.stamp < AGE, 'old state')
            stats['up_min'] = min(stats['up_min'], float(x.up))
            stats['leg_dq_peak'] = max(stats['leg_dq_peak'],
                                       float(max(abs(v) for v in dq_raw[:12])))
            stats['wheel_dq_peak'] = max(stats['wheel_dq_peak'],
                                         float(max(abs(v) for v in dq_raw[12:])))
            stats['gyro_peak'] = max(stats['gyro_peak'],
                                     float(max(abs(v) for v in x.gyro)))
            if now >= tele_next:
                err = None if target is None else round(max(
                    abs(float(a) - float(b)) for a, b in zip(target, q_raw[:12])), 4)
                trace('TELEM', t_ms=round((now - t_begin) / MS, 1),
                      up=round(float(x.up), 4),
                      dqleg=round(float(max(abs(v) for v in dq_raw[:12])), 3),
                      dqw=round(float(max(abs(v) for v in dq_raw[12:])), 3),
                      n=n, err=err, ph=pose.phase)
                tele_next = now + 100 * MS

            if pose_t0 is None:
                if ramp_start is None:
                    require(now - t_begin < 2500 * MS, 'FOC enable timeout')
                    if n == 16:
                        if enabled_since is None:
                            enabled_since = now
                    else:
                        enabled_since = None
                    if (now - t_begin >= 500 * MS and enabled_since is not None
                            and now - enabled_since >= 200 * MS):
                        ramp_start = now
                        phase = 'RAMP'
                    kd = 0.
                else:
                    require(n == 16, 'FOC loss')
                    elapsed = now - ramp_start
                    if elapsed >= 1000 * MS:
                        pose_t0 = now
                    kd = 3. * min(1., elapsed / 1e9)
                if pose_t0 is None:
                    if phase != last_phase:
                        trace('PHASE', phase=phase, ms=round((now - t_begin) / MS, 1))
                        last_phase = phase
                    publish(damp_plan(x.q, kd, crc), now)
                    sent += 1
                    continue

            require(n == 16, 'FOC loss in pose phase')
            ms = (now - pose_t0) // MS
            if ms >= 9960:
                break
            if ms != last_ms:
                up = float(x.up)
                gyro = float(max(abs(v) for v in x.gyro))
                target = pose.reference(int(ms), q_raw, dq_raw, up, gyro)
                last_ms = ms
                if pose.phase != last_phase:
                    trace('PHASE', phase=pose.phase, ms=last_ms,
                          count=pose.last)
                    last_phase = pose.phase
            if target is None:
                pkt = damp_plan(x.q, 3.0, crc)
            else:
                pkt = stand_plan(target, crc)
            publish(pkt, now)
            sent += 1

        trace('SEQUENCE_END', sent=sent, skipped=skipped, pose_phase=pose.phase,
              last_ms=last_ms, elapsed_ms=round((clock() - t_begin) / MS, 1),
              **{k: round(v, 5) for k, v in stats.items()})
    finally:
        if tx is not None:
            del tx
        gc.enable()
        gc.collect()
        trace('TX_CLOSED', sent=sent, skipped=skipped, phase=phase,
              last_ms=last_ms,
              **{k: round(v, 5) for k, v in stats.items()})

    require(len(endpoints(cmd)) == 0, 'writer still visible after close')
    after = checkmode(rpc)
    trace('OWNER_AFTER', mode=after)
    require(after == before, 'unexpected owner after close')

    # Read-only feedback after the writer is gone: record whether motors fell
    # back to mode 0.  No LowCmd echo is read here (r07 saw invalid samples).
    t = clock()
    frames = 0
    final_modes = None
    while clock() - t < 700 * MS:
        try:
            s = w.receive()
        except Exception as err:
            trace('POST_READ_FAULT', why=repr(err))
            break
        if s is not None:
            frames += 1
            final_modes = [m.mode for m in s.motor_state[:16]]
    trace('DONE', mode=after, lowcmd_writers=len(endpoints(cmd)),
          post_frames=frames, final_modes=final_modes,
          motor_modes_zero=(final_modes is not None and not any(final_modes)),
          pose_phase=pose.phase, last_ms=last_ms,
          rc_valid=rc_stats['valid'], rc_zero=rc_stats['zero'])
    try:
        logfh.close()
    except Exception:
        pass
    return 0


def _light(s):
    """Cheap telemetry from an already Session.validated HG LowState."""
    ms = s.motor_state[:16]
    n = sum(1 for m in ms if m.mode == 1)
    quat = s.imu_state.quaternion
    up = 1. - 2. * (quat[1] * quat[1] + quat[2] * quat[2])
    dqleg = max(abs(m.dq) for m in ms[:12])
    dqw = max(abs(m.dq) for m in ms[12:16])
    gyro = max(abs(g) for g in s.imu_state.gyroscope)
    return n, up, dqleg, dqw, gyro


def run_fsm(smoke=None, am7_clip=None):
    """Full factory-remote state machine (r06 fsm.py + r06 policy.py) on real DDS.

    WAIT --A--> GETUP -> SETTLE -> STAND
    STAND --B--> FLAT --Y--> RETURN -> STAND
    STAND --L1,B--> PREP -> RISE -> GLIDE --Y--> LAND -> RETURN -> STAND
    STAND --L1+R1,Y (50 frames)--> FLIP -> STAND
    FLAT --zero command + qualified hold--> Y/RETURN -> stable STAND -> FLIP
    X / invalid remote / any fsm fault -> STOP -> abort, writer closed.

    While the FSM is in WAIT the loop keeps a passive hold: kd=1 (user
    request 2026-12-31, was 3; ramp now ends at the same 1.0),
    kp=0 on all 16 axes (the same command the --pose RAMP ends with).
    From the first FSM output on, the newest encoded packet is repeated at
    500 Hz until the next 50 Hz policy step (TTL 100 ms by user request; was 25 ms).
    """
    global lib, logfh, async_log
    require_motion_release(HERE,'am7' if am7_clip is not None else 'fsm')
    lower = Pose(*tables(UP))
    logfh = open(HERE / (('trace_am7-' if am7_clip is not None else 'trace_fsm-')
                         + str(os.getpid()) + '.jsonl'), 'x')
    trace('REVISION', policy_id=VERSION, runtime_sha256=sha(HERE/'orin_release.json'))
    lib = preflight()

    from net import load as load_nets
    from handover import Session
    nets = load_nets()
    trace('NETS_LOADED', keys=sorted(nets))
    seven = None
    if am7_clip is None:
        session = Session(nets, coalesce=True)
        trace('SESSION_READY', state=session.fsm.state)
    else:
        from am7 import Seven, Reserve, verified_bank, MENU
        bank = verified_bank()
        reserve = Reserve(bank, list(MENU))
        seven = Seven(nets, reserve)
        session = None
        trace('SESSION_READY', state=seven.state, am7_clip=am7_clip)

    init(False)
    dp = DomainParticipant(0)
    rx = DataReader(dp, Topic(dp, 'rt/lowstate', LowState_),
                    qos=Qos(Policy.History.KeepLast(16)))
    ctopic = Topic(dp, 'rt/lowcmd', LowCmd_)
    cmd = DataReader(dp, ctopic)
    rpc = MotionSwitcherClient()
    rpc.SetTimeout(3.)
    rpc.Init()
    time.sleep(1.0)

    before = checkmode(rpc)
    trace('PREFLIGHT', mode=before, lowcmd_writers=len(endpoints(cmd)),
          lowstate_sources=len(endpoints(rx)))
    if before == ('ai', '1'):
        # ---- one-shot factory handoff, the r07-proven sequence ------------
        # After an Orin reboot the factory mode returns to 'ai' with its
        # resting command (mode 1, kp=0, kd=8 legs / 0.5 wheels, q=dq=tau=0)
        # and the robot lying prone.  We accept ONLY that state as the
        # pre-release state, call ReleaseMode exactly once, then require the
        # empty mode / zero writer / 16 axes mode 0 before touching anything.
        require(len(endpoints(cmd)) == 1, 'factory ai writer count')
        w = Watch(rx)
        crc0 = CRC()
        # Watch.__init__ drains the reader; right after a fresh boot the first
        # receive() can legitimately be empty.  Wait up to 3 s for the first
        # state instead of aborting on None (this was the post-reboot
        # 'no state' failure).  Only then start the 650 ms resting window.
        first = clock() + 3_000 * MS
        while w.last is None and clock() < first:
            w.receive()
            if w.last is None:
                time.sleep(.001)
        require(w.last is not None, 'no state')
        t0 = clock()
        cmd_count = 0
        while clock() - t0 < 650 * MS:
            w.receive()
            s = w.last
            q_raw, dq_raw, x, n = snapshot(s)
            require(n == 16, 'factory axes not enabled')
            require(float(x.up) > .92, 'factory not upright')
            require(max(abs(a - b) for a, b in zip(q_raw, PRONE)) < .2,
                    'factory not prone')
            require(max(abs(v) for v in x.gyro) < 2., 'factory gyro')
            for raw, info in take(cmd):
                m = LowCmd_.deserialize(raw)
                require(m.mode_machine == 2 and m.mode_pr == 0
                        and m.crc == crc0.Crc(m), 'factory HG')
                for i, mo in enumerate(m.motor_cmd[:16]):
                    require(mo.mode == 1 and mo.kp == 0.
                            and mo.kd == (8. if i < 12 else .5)
                            and mo.tau == 0. and mo.dq == 0., 'factory not resting')
                cmd_count += 1
        require(cmd_count > 20, 'too few factory commands')
        require(checkmode(rpc) == ('ai', '1'), 'factory mode changed')
        trace('FACTORY_RESTING', states=w.count, commands=cmd_count)
        rc, _ = rpc.ReleaseMode()
        trace('RELEASE_REPLY', rc=rc)
        require(rc == 0, 'release not acknowledged')
        # r07 saw the same: after rc=0 and empty mode the old factory writer
        # can linger for many seconds before its endpoint disappears.  Wait up
        # to 30 s for zero writers (never send while it is still there).
        limit = clock() + 30 * 10 ** 9
        while True:
            cur = checkmode(rpc)
            if cur[0] == '':
                break
            require(cur == ('ai', '1') and clock() < limit, 'release mode')
            time.sleep(.25)
        trace('RELEASED', mode=cur)
        while endpoints(cmd) and clock() < limit:
            time.sleep(.05)
        require(not endpoints(cmd), 'foreign writer after release')
        time.sleep(.55)
        require(checkmode(rpc)[0] == '', 'mode re-acquired')
        w = Watch(rx)
        t0 = clock()
        frames = 0
        modes = set()
        while clock() - t0 < 650 * MS:
            w.receive()
            for s in w.new:
                frames += 1
                modes.add(tuple(m.mode for m in s.motor_state[:16]))
        require(frames > 300 and modes == {(0,) * 16},
                'axes not disabled after release')
        trace('RELEASE_DISABLED_OK', frames=frames)
        # The cmd reader was opened while the factory ai writer was active; its
        # queued LowCmd samples (and the final invalid sample when that writer
        # vanished) are leftovers, not a live writer.  Drop them now that the
        # mode is empty and endpoints(cmd) is already empty; otherwise the
        # pre-attach `unexpected LowCmd before attach` check sees the stale queue.
        drained = 0
        while True:
            batch = ddspy_take(cmd._ref, 64)
            if not isinstance(batch, list) or not batch:
                break
            drained += len(batch)
        trace('DRAINED_FACTORY_CMD', samples=drained)
        before = checkmode(rpc)

    require(before == ('', '1'), 'requires released empty mode')
    require(len(endpoints(cmd)) == 0, 'LowCmd writer already exists')
    require(len(endpoints(rx)) == 1, 'LowState source count')

    w = Watch(rx)
    t = clock()
    n0 = w.count
    while clock() - t < 600 * MS:
        s = w.receive()
        if s is not None:
            snapshot(s)  # strict neutral remote before enabling
        require(len(endpoints(cmd)) == 0, 'writer appeared during read-only verify')
    require(w.count - n0 > 250, 'too few states in read-only verify')
    require(checkmode(rpc) == before, 'mode changed during read-only verify')
    s = w.last
    q_raw, dq_raw, x, n = snapshot(s)
    require(n == 0, 'axes already enabled')
    require(float(x.up) > .92, 'not upright')
    require(max(abs(a - b) for a, b in zip(q_raw, PRONE)) < .2, 'not prone')
    require(max(abs(v) for v in x.gyro) < 2., 'gyro')
    require(max(abs(v) for v in dq_raw[:12]) < 7., 'leg speed')
    require(max(abs(v) for v in dq_raw[12:]) < 6., 'wheel speed')
    trace('RELEASED_OK', frames=w.count, upright=round(float(x.up), 5), enabled=n,
          rc_valid=rc_stats['valid'], rc_zero=rc_stats['zero'])
    require(clock() - w.stamp < AGE, 'stale before attach')

    gc.collect()
    gc.disable()
    tx = None
    crc = CRC()
    sent = skipped = 0
    enabled_since = None
    ramp_start = None
    t_begin = None
    due = None
    stats = dict(up_min=1.0, leg_dq_peak=0.0, wheel_dq_peak=0.0, gyro_peak=0.0)
    last_sent = None
    gap_peak = 0
    monitor = Feedback()
    schedule = Schedule()
    current = None
    veto_first = False
    last_keys = None
    finish = False
    down_start = None
    down_ms = -1
    down_pkt = None
    worker = None
    warning = False
    phase = 'WAIT'
    err_text = ''
    was_absent = None
    am_due = None
    am_packet = None
    am_ts = None
    am_selected = False
    am_last_clip = None
    am_menu = None
    am_down_start = None
    am_down_ms = -1
    am_down_pkt = None
    try:
        worker = None if seven is not None else Worker(Processor(session))
        async_log = AsyncTrace(emit)
        tx = DataWriter(dp, ctopic)
        t = clock()
        while clock() - t < 1500 * MS:
            w.receive(allow_gap=True)
            if (clock() - w.stamp < AGE and len(endpoints(cmd)) == 1
                    and len(endpoints(tx, True)) >= 1):
                break
            time.sleep(.001)
        own = endpoints(cmd)
        readers = endpoints(tx, True)
        require(len(own) == 1 and len(readers) >= 1, 'writer/subscriber not matched')
        require(not take(cmd), 'unexpected LowCmd before attach')
        trace('ATTACH', writers=1, readers=len(readers))
        w.receive(allow_gap=True)
        require(clock() - w.stamp < AGE, 'stale before start')
        t_begin = clock()
        due = t_begin

        def publish(packet, target_ns=None):
            nonlocal last_sent, gap_peak
            wire = to_cdr(packet)
            require(endpoints(cmd) == own and endpoints(tx, True) == readers,
                    'DDS contention or receiver change')
            now = clock()
            require(w.stamp is not None and 0 <= now - w.stamp < AGE, 'old state')
            if target_ns is not None:
                require(0 <= now-target_ns < TTL, 'policy target expired')
            if last_sent is not None:
                gap = now - last_sent
                require(gap < AGE, 'command gap')
                gap_peak = max(gap_peak, gap)
            require(ddspy_write(tx._ref, wire) >= 0, 'DDS publish error')
            last_sent = now
            echo = take(cmd)
            require(len(echo) == 1 and echo[0][0] == wire
                    and echo[0][1].publication_handle in own, 'command echo')

        def pace():
            nonlocal due, skipped
            until(due)
            now = clock()
            if now - due >= SLOT:
                skip = (now - due) // SLOT
                skipped += skip
                due += skip * SLOT
            due += SLOT
            return now

        # ---- passive enable + kd ramp (same r07 sequence as --pose) ---------
        while True:
            pace()
            w.receive()
            for sample in w.new[:-1]:
                _,_,_,enabled = snapshot(sample)
                if enabled != 16:
                    enabled_since = None
                    require(ramp_start is None,'FOC loss')
            s = w.last
            require(s is not None, 'no state')
            q_raw, dq_raw, x, n = snapshot(s)
            now = clock()
            require(now - w.stamp < AGE, 'old state')
            if ramp_start is None:
                require(now - t_begin < 2500 * MS, 'FOC enable timeout')
                if n == 16:
                    if enabled_since is None:
                        enabled_since = now
                else:
                    enabled_since = None
                if (now - t_begin >= 500 * MS and enabled_since is not None
                        and now - enabled_since >= 200 * MS):
                    ramp_start = now
                    trace('PHASE', phase='RAMP',
                          ms=round((now - t_begin) / MS, 1))
                kd = 0.
            else:
                require(n == 16, 'FOC loss')
                elapsed = now - ramp_start
                if elapsed >= 1000 * MS:
                    monitor.feed(s,w.stamp,True)
                    break
                kd = 1.0 * min(1., elapsed / 1e9)
            publish(damp_plan(x.q, kd, crc))
            sent += 1

        trace('FSM_ARMED', state='WAIT', wait_only=smoke is not None)
        tele_next = clock()
        smoke_end = None if smoke is None else clock() + int(float(smoke) * 1e9)
        standby_pkt = damp_plan(np.zeros(12), 1.0, crc)

        while True:
            pace()
            w.receive()  # source, backlog, tick and CRC on every received frame
            for s in w.new:
                monitor.feed(s, w.stamp, phase == 'WAIT')
            now = clock()
            if monitor.sample is None:
                require(now-w.stamp < AGE, 'initial state')
                publish(standby_pkt)
                sent += 1
                continue
            monitor.check(now)
            if monitor.rc_events:
                for what, when_ns, held_key in monitor.rc_events:
                    trace('RC_LOST' if what == 'lost' else 'RC_RECONNECT',
                          state=phase, at_ms=round((when_ns - t_begin) / MS, 1),
                          keys=held_key)
                monitor.rc_events.clear()
            if monitor.absent != was_absent:
                trace('RC_ABSENT_WAIT' if monitor.absent else 'RC_PRESENT', epoch=monitor.epoch)
                was_absent = monitor.absent
            x = monitor.sample
            n, up, dqleg, dqw, gyro = _light(w.last)
            stats['up_min'] = min(stats['up_min'], up)
            for key, val in [('leg_dq_peak',dqleg), ('wheel_dq_peak',dqw), ('gyro_peak',gyro)]:
                stats[key] = max(stats[key],val)
            if not warning and now-t_begin >= FSM_MAX-30_000*MS:
                trace('FINISH_WARNING', state=phase)
                warning = True
            if not finish and now-t_begin >= FSM_MAX:
                trace('FINISH_REQUEST', state=phase, reason='duration')
                finish = True
            # A smoke session is structurally unable to leave WAIT.
            if smoke_end is not None and now >= smoke_end:
                require(phase=='WAIT','smoke state')
                trace('SMOKE_END', state=phase, sent=sent)
                break
            if am7_clip is not None:
                # ---- AM7 hardware candidate: direct Seven.advance scheduler ----
                # The old Worker/Schedule path is 50 Hz only.  Here the same
                # 500 Hz writer thread (this loop) calls Seven.advance on the
                # exact next_ns grid: 20 ms normal, 5 ms inside AM_PREPARE /
                # AM_TRACK / AM_RETURN.  Height is intentionally not supplied
                # (user decision: height guard removed).
                # 2026-12-31 user: action choice is now the AM7 state-machine
                # combination keys (Seven._route), not a terminal selection.
                # After STAND, Y (hold ~1 s, existing finish semantics) starts
                # the Pose controlled lower; after END we reset the machine to
                # WAIT, so A can stand again and another test can start.
                if am_down_start is not None:
                    ms = (now - am_down_start) // SLOT * 2
                    if ms != am_down_ms:
                        am_down_ms = ms
                        ref = lower.lower(ms, x.q[SLOTS], x.dq[SLOTS],
                                          float(x.up), max(abs(x.gyro)))
                        if lower.phase != phase:
                            trace('FSM', state=lower.phase, prev=phase)
                            phase = lower.phase
                        if phase != 'END':
                            am_down_pkt = standby_pkt if ref is None else stand_plan(ref, crc)
                    if phase != 'END':
                        publish(am_down_pkt)
                        sent += 1
                        continue
                    trace('AM7_REPRONE_DONE', state='WAIT', sent=sent,
                          t_ms=round((now-t_begin)/MS,1))
                    am_down_start = None
                    am_down_ms = -1
                    am_down_pkt = None
                    lower = Pose(*tables(UP))
                    seven.enter('WAIT', x)
                    seven.finishing = False
                    seven.lower_ready = False
                    seven.finish_since = None
                    seven.post_flip = None
                    seven.auto_since = None
                    seven.auto_stage = None
                    seven.next_ns = None
                    seven.last = None
                    seven.keys = 0
                    phase = 'WAIT'
                    reloaded = False
                    if am_last_clip is not None and am_last_clip not in reserve.fresh:
                        last_sent = None
                        reserve.prepare(am_last_clip)
                        trace('AM7_RELOAD', clip=am_last_clip)
                        reloaded = True
                    am_last_clip = None
                    if reloaded:
                        # reserve.prepare() loads a 31MB model (~188 ms on Orin
                        # in trace_am7-3407).  The old Watch.stamp is stale after
                        # that pause (old state -> HARD_STOP), so allow the one
                        # gap, then re-create Feedback from the fresh frames.
                        w.receive(allow_gap=True)
                        monitor = Feedback()
                        for s in w.new:
                            monitor.feed(s, w.stamp, phase == 'WAIT')
                        now = clock()
                        monitor.check(now)
                        x = monitor.sample
                        trace('AM7_RELOAD_FEEDBACK',
                              age_ms=round((now-w.stamp)/MS,2),
                              tick=monitor.tick, keys=monitor.key)
                    am_due = now
                    am_packet = None
                    am_ts = None
                if am_due is None:
                    am_due = now
                if now >= am_due:
                    if monitor.remote is None:
                        rk, ra = 0, np.zeros(5)
                    else:
                        rk, ra = int(monitor.remote[0]), monitor.remote[1]
                    raw_remote = struct.pack('<2sH5f16x', b'\x55\x51', rk,
                                             -float(ra[1]), -float(ra[2]),
                                             float(ra[3]), float(ra[4]), float(ra[0]))
                    call_ns = am_due
                    plan = seven.advance(call_ns, x, raw_remote, None,
                                         finish=finish, edge=None)
                    am_due = seven.next_ns
                    if seven.state != phase:
                        trace('FSM', state=seven.state, prev=phase, count=seven.count)
                        phase = seven.state
                    if plan is None:
                        am_packet = None
                        am_ts = None
                    else:
                        am_packet = encode(plan, x, 2, crc)
                        am_ts = call_ns
                    if seven.selected is not None:
                        am_last_clip = seven.selected
                        if am_last_clip != am_selected:
                            am_selected = am_last_clip
                            trace('AM7_SELECT', clip=am_last_clip, state=seven.state)
                    if seven.menu != am_menu:
                        am_menu = seven.menu
                        trace('AM7_MENU', menu=am_menu, state=seven.state,
                              pending=seven.pending)
                    if (am_down_start is None and seven.lower_ready
                            and monitor.remote is not None and monitor.key == 0
                            and not monitor.remote[1].any()):
                        require(seven.state == 'STAND', 'unqualified down')
                        lower.begin_down(x.q[SLOTS], x.dq[SLOTS],
                                         float(x.up), max(abs(x.gyro)))
                        am_down_start = now
                        am_down_ms = -1
                        am_down_pkt = None
                        phase = 'DOWN'
                        trace('FSM', state=phase, prev='STAND')
                if am_packet is None:
                    publish(standby_pkt)
                else:
                    publish(am_packet, am_ts)
                if last_keys != monitor.key:
                    last_keys = monitor.key
                    trace('KEY', keys=last_keys,
                          axes=None if monitor.remote is None else monitor.remote[1].tolist())
                if now >= tele_next:
                    trace('TELEM', state=phase, am7_clip=am7_clip,
                          keys=monitor.key, count=seven.count, stable=seven.stable,
                          quiet=seven.quiet, menu=seven.menu, tick=monitor.tick,
                          validated=monitor.total, feedback_ms=round((now-monitor.stamp)/MS,3),
                          rc_lost=int(monitor.rc_lost), finishing=finish,
                          t_ms=round((now-t_begin)/MS,1))
                    tele_next = now + 250*MS
                sent += 1
                continue
            if down_start is None:
                out = worker.poll(now)
                if out is not None and veto_first_target(out,phase,monitor,finish):
                    require(phase=='STAND' and current is not None and current.state=='STAND',
                            'invalid flip predecessor')
                    trace('FLIP_CANCEL',state=phase,reason='input_changed_before_first_target')
                    veto_first=True
                    out=None
                if out is not None:
                    require(out.state=='WAIT' or out.epoch==monitor.epoch,'RC changed during start')
                    if phase!=out.state:
                        trace('FSM', state=out.state, prev=phase, count=out.count,
                              keys=out.keys, rise_elapsed=out.transfer_s)
                    if out.land_event:
                        trace('BIPED_RETURN', state=out.state, result=out.land_event, glide=out.glide)
                    if out.flip_reason and (current is None or out.flip_reason!=current.flip_reason):
                        trace('FLIP_GATE', state=out.state, keys=out.keys, reason=out.flip_reason,
                              stable=out.stable, chord=out.chord, arm=out.arm, required=50)
                    if current and current.arm and not out.arm and out.state!='FLIP' and not out.auto:
                        trace('FLIP_CANCEL', held=current.arm, keys=out.keys, required=50)
                    phase = out.state
                    current = out
                    if out.stopping and not finish:
                        trace('FINISH_REQUEST', state=phase, reason='operator')
                        finish = True
                    if out.lower_ready and monitor.remote is not None and monitor.key==0 and not monitor.remote[1].any():
                        require(phase=='STAND' and finish,'unqualified down')
                        raw_q, raw_dq = x.q[SLOTS], x.dq[SLOTS]
                        lower.begin_down(raw_q,raw_dq,float(x.up),max(abs(x.gyro)))
                        down_start = now
                        phase = 'DOWN'
                        trace('FSM', state=phase, prev='STAND')
                if finish and phase=='WAIT' and worker.pending is None:
                    trace('FINISH_WAIT', sent=sent)
                    break
                if (down_start is None and worker.pending is None
                        and schedule.due(now,monitor.progress)):
                    worker.submit(Job(now,monitor.stamp,x,monitor.remote,monitor.epoch,
                                      finish,monitor.break_hold,smoke is not None,veto_first,
                                      monitor.y_seq,not monitor.rc_lost))
                    veto_first=False
            if last_keys!=monitor.key:
                last_keys=monitor.key
                trace('KEY',keys=last_keys, axes=None if monitor.remote is None else monitor.remote[1].tolist())
            if now>=tele_next:
                trace('TELEM',state=phase,n=n,up=round(up,5),dqleg=round(dqleg,3),dqw=round(dqw,3),
                      glide=current.glide if current else None,
                      keys=last_keys,count=current.count if current else 0,
                      stable=current.stable if current else 0, quiet=current.quiet if current else 0,
                      chord=int(current.chord) if current else 0,
                      arm=current.arm if current else 0, tick=monitor.tick, validated=monitor.total,
                      age=None if not current else round((now-current.input_ns)/MS,2),
                      feedback_ms=round((now-monitor.stamp)/MS,3),
                      policy_peak_ms=round(schedule.peak/MS,3), missed=schedule.missed,
                      rc_lost=int(monitor.rc_lost), rc_lost_frames=monitor.rc_lost_frames,
                      rc_reconnects=monitor.rc_reconnects,
                      finishing=finish, t_ms=round((now-t_begin)/MS,1))
                tele_next=now+250*MS
            if down_start is not None:
                # Use the measured 2 ms down table, not a 50 Hz approximation.
                ms=(now-down_start)//SLOT*2
                if ms!=down_ms:
                    down_ms=ms
                    ref=lower.lower(ms,x.q[SLOTS],x.dq[SLOTS],float(x.up),max(abs(x.gyro)))
                    if lower.phase!=phase:
                        trace('FSM',state=lower.phase,prev=phase)
                        phase=lower.phase
                    if phase=='END':break
                    down_pkt=standby_pkt if ref is None else stand_plan(ref,crc)
                publish(down_pkt)
            elif phase=='WAIT':
                publish(standby_pkt)
            else:
                require(current is not None and current.packet is not None,'missing target')
                publish(current.packet,current.input_ns)
            sent+=1
    except BaseException as exc:
        err_text=repr(exc)
        failed=clock()
        pending=worker.pending if worker else None
        trace('HARD_STOP',state=phase, why=err_text, tick=monitor.tick,
              progress=monitor.progress, policy_peak_ms=schedule.peak/MS,
              last_target_ms=None if not current else (failed-current.input_ns)/MS,
              pending_ms=None if pending is None else (failed-pending)/MS,
              last_send_ms=None if last_sent is None else (failed-last_sent)/MS,
              **w.metrics(failed))
        raise
    finally:
        # Never replay a command or hand control to a second owner on a fault.
        if tx is not None:
            del tx
        if worker is not None:worker.close()
        gc.enable()
        trace('TX_CLOSED', sent=sent, skipped=skipped, state=phase,
              fault=err_text, gap_peak_ms=round(gap_peak/MS,3),
              log_dropped=async_log.dropped if async_log else 0,
              rc_loss_events=monitor.rc_loss_events, rc_lost_frames=monitor.rc_lost_frames,
              rc_reconnects=monitor.rc_reconnects,
              **{k:round(v,5) for k,v in stats.items()})
        if async_log is not None:
            async_log.close()
            async_log=None
        gc.collect()
    require(len(endpoints(cmd))==0,'writer still visible after close')
    after=checkmode(rpc)
    trace('OWNER_AFTER',mode=after)
    require(after==before,'unexpected owner after close')
    return 0

def main():
    args = sys.argv[1:]
    try:
        if args == ['--check']:
            return read_only_check()
        if args == ['--pose']:
            return run_pose()
        if len(args) == 2 and args[0] == '--fsm-smoke':
            return run_fsm(smoke=float(args[1]))
        if args == ['--am7']:
            return run_fsm(am7_clip='menu')
        if not args:
            return run_fsm()
        print('usage: field_session.py [--check|--pose]  (no args = full remote FSM)',
              file=sys.stderr)
        return 2
    except BaseException as err:
        trace('ABORT', why=repr(err))
        raise


if __name__ == '__main__':
    sys.exit(main())
