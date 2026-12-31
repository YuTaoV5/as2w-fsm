"""Timing primitives. No DDS participants. Control jobs have one owner and no backlog."""
import time
import threading
import queue
from dataclasses import dataclass
import numpy as np
from sdk_read import decode_state
from fsm import X, Y, L1, R1, FLIP, settled
from policy import C

MS=1_000_000
PERIOD=round(C['step_dt']*1e9)
if PERIOD!=20*MS:raise ValueError('controller period')
# Hardware observation 2026-12-31 (Orin, released mode, 1578 LowState frames /
# 1.5 s): tick-change arrival gaps reached 21.12 ms (19.8 ms also seen) even
# though mean is 0.99 ms.  The FSM03 Watch/Feedback stamp advances only when
# the tick progresses, so the theoretical 20 ms limit trips on the real robot
# (state processing timeout batch=1 dt=29.34ms / trace_fsm-4286).  40 ms keeps
# the same "stale feedback aborts" semantics with a margin over that real gap.
AGE=40*MS
CONTROL_LIMIT=50*MS
TTL=100*MS
# 2026-12-31 user request: greatly widen the fatal gyro sanity gate (was 20).
# 096 recorded gyro peak is 24.143 rad/s (61 substeps >=20), which tripped the
# old general Feedback check long before AM7's own guards.  60 rad/s is >2.4x
# that recorded peak.  This is NOT the "settled" gyro<0.35 criterion.
GYRO_MAX=60.

class Feedback:
    """Watch validates source/CRC for every sample, including duplicates.
    This stage checks each motor and button before selecting the latest input."""
    def __init__(self):
        self.tick=None
        self.sample=None
        self.remote=None
        self.stamp=None
        self.epoch=0
        self.absent=False
        self.total=0
        self.progress=0
        self.key=None
        self.break_hold=0
        self.offline_changes=0
        # FSM03_REAL remote-loss policy (2026-12-31, user request):
        # a missing/invalid RC block is NOT fatal.  Hold the last valid
        # (keys, axes) input until a valid frame arrives again (reconnect).
        self.last_rc=None
        self.rc_lost=False
        self.rc_lost_since=None
        self.rc_lost_frames=0
        self.rc_loss_events=0
        self.rc_reconnects=0
        self.rc_events=[]
        self.raw_invalid=False
        self.y_seq=0

    def feed(self,s,stamp,waiting):
        x,rc=decode_state(s,absent_wait=waiting,remote_loss=True)
        if s.motor_state[0].mode!=1:raise ValueError('FOC loss')
        if max(abs(x.gyro))>=GYRO_MAX:raise ValueError('gyro invalid')
        if rc is not None and rc[0]&X:raise ValueError('X')
        self.total+=1
        if self.tick is not None:
            delta=(s.tick-self.tick)&0xffffffff
            if delta>=0x80000000:raise ValueError('state tick regression')
            if stamp-self.stamp>=AGE:raise ValueError('state progress timeout')
        raw_invalid=rc is None
        if (not raw_invalid and not self.rc_lost and self.key is not None
                and rc[0]==Y and not (self.key & Y) and s.tick!=self.tick):
            self.y_seq+=1
        if raw_invalid:
            if self.last_rc is None:
                # Before the first valid RC frame only WAIT is allowed to see
                # an absent block (the original absent/epoch handshake).
                if not waiting:raise ValueError('remote')
            else:
                # Hold the previous valid remote input unchanged.
                if not self.rc_lost:
                    self.rc_lost=True
                    self.rc_lost_since=stamp
                    self.rc_loss_events+=1
                    self.rc_events.append(('lost',stamp,self.last_rc[0]))
                self.rc_lost_frames+=1
                rc=self.last_rc
        else:
            self.last_rc=rc
            if self.rc_lost:
                self.rc_lost=False
                self.rc_reconnects+=1
                self.rc_events.append(('reconnect',stamp,rc[0]))
        # An RC dropout before any valid input invalidates neutral history,
        # including within a batch (unchanged WAIT startup behaviour).
        if (rc is None)!=self.absent:
            self.absent=rc is None
            self.epoch+=1
        if rc is None or rc[0]!=self.key or rc[1].any():
            self.break_hold+=1
        self.key=None if rc is None else rc[0]
        raw=bytes(s.wireless_remote)
        if self.tick==s.tick:
            if raw!=self.raw and not (raw_invalid or self.raw_invalid or self.rc_lost):
                # Reject contradictory repeats rather than resetting freshness.
                raise ValueError('conflicting RC')
            return
        self.tick=s.tick
        self.raw=raw
        self.raw_invalid=raw_invalid
        self.sample=x
        self.remote=rc
        self.stamp=stamp
        self.progress+=1

    def check(self,now):
        if self.stamp is None or not 0<=now-self.stamp<AGE:
            raise ValueError('state progress timeout')

class Schedule:
    """Use an absolute clock, not 'last actual wakeup + period'."""
    def __init__(self):
        self.next=None
        self.last=None
        self.progress=None
        self.missed=0
        self.peak=0

    def due(self,now,progress):
        if self.next is None:self.next=now
        if self.last is not None and not 0<=now-self.last<=CONTROL_LIMIT:
            raise ValueError('policy progress timeout')
        if now<self.next or progress==self.progress:return False
        # Do not fire a second inference immediately after a delayed step.
        if self.last is not None and now-self.last<PERIOD//2:return False
        lost=(now-self.next)//PERIOD
        self.next+=(lost+1)*PERIOD
        self.missed+=lost
        if self.last is not None:self.peak=max(self.peak,now-self.last)
        self.last=now
        self.progress=progress
        return True

@dataclass(frozen=True)
class Job:
    now:int
    sample_ns:int
    x:object
    remote:object
    epoch:int
    finish:bool
    break_hold:int
    wait_only:bool=False
    veto_first:bool=False
    y_seq:int=0
    radio_valid:bool=True

@dataclass(frozen=True)
class Result:
    input_ns:int
    epoch:int
    packet:object
    state:str
    count:int
    stable:int
    quiet:int
    chord:bool
    arm:int
    stopping:bool
    lower_ready:bool
    keys:int
    transfer_s:object
    flip_reason:object
    hold_id:int
    auto:bool
    glide:object=None
    land_event:object=None

def veto_first_target(out,phase,monitor,finish):
    """Validate fresh feedback after inference, before the first flip write."""
    if out.state!='FLIP' or phase=='FLIP':return False
    return (phase!='STAND' or out.count!=0 or finish or monitor.remote is None or
            monitor.break_hold!=out.hold_id or monitor.remote[0]!=FLIP or
            monitor.remote[1].any() or (out.auto and not settled(monitor.sample)))

class Processor:
    """Only the policy thread touches Machine/ONNX or the encoder's CRC."""
    def __init__(self,session):
        self.session=session
        self.epoch=None
        self.hold=None
        self.y_seq=0

    def step(self,job):
        f=self.session.fsm
        f.rc_fresh=job.radio_valid
        f.y_pulse=(job.radio_valid and job.y_seq!=self.y_seq and f.state in ('RISE','GLIDE'))
        self.y_seq=job.y_seq
        if job.veto_first:f.veto_unpublished_flip(job.x)
        if job.epoch!=self.epoch:
            if self.epoch is not None:
                f.disconnect_wait()
                self.session.last_step=None
            self.epoch=job.epoch
        interrupted=None
        if job.finish:
            if f.auto_since is not None:interrupted='cancel_finish'
            f.request_finish()
        if self.hold!=job.break_hold:
            if f.auto_since is not None:
                f.cancel_auto('interrupted')
                interrupted='cancel_interrupted'
            if (f.state=='FLAT' and f.arm and job.remote is not None and
                    job.remote[0]==FLIP):
                f.cancel_auto('interrupted')
                interrupted='cancel_interrupted'
            f.arm=0
            if f.state=='STAND':
                f.finish_since=None
                # Multiple transitions or a stick excursion between samples
                # must not be mistaken for a single clean shoulder edge.
                if self.hold is not None and job.break_hold-self.hold>1:
                    f.chord=False
                    f.quiet=0
        self.hold=job.break_hold
        pkt=None
        if job.remote is None or job.wait_only:
            f.disconnect_wait()
        else:
            keys,axes=job.remote
            pkt=self.session.policy_step(job.x,keys,axes,job.now/1e9,2)
        if pkt is None and f.state!='WAIT':raise ValueError('missing target')
        gate=interrupted or f.flip_status or f.auto_stage
        if gate is None and f.keys==FLIP and f.state!='FLIP':
            if f.state!='STAND':gate='requires_stand'
            elif f.finishing or f.post_flip is not None:gate='transition_busy'
            elif f.stable<15:gate='unstable'
            elif job.remote[1].any():gate='sticks'
            elif not f.arm:gate='no_valid_prefix'
            else:gate='holding'
        elif gate is None and f.keys==(L1|R1) and f.state in ('STAND','FLAT'):
            gate='prefix' if f.chord else 'prefix_rejected'
        sec=job.now/1e9-f.rise_start if f.rise_start is not None and f.state in ('RISE','GLIDE') else None
        return Result(job.sample_ns,job.epoch,pkt,f.state,f.count,f.stable,f.quiet,
                      f.chord,f.arm,f.finishing,f.lower_ready,f.keys,sec,gate,job.break_hold,
                      f.auto_since is not None or gate=='auto_y_complete',f.glide_info,f.land_event)

class Worker:
    """Bounded one-job mailbox. A pending result must be consumed before submit."""
    def __init__(self,processor,clock=time.monotonic_ns):
        self.processor=processor
        self.clock=clock
        self.work=queue.Queue(1)
        self.done=queue.Queue(1)
        self.pending=None
        self.cancel=threading.Event()
        self.thread=threading.Thread(name='fsm-policy',target=self._run,daemon=True)
        self.thread.start()

    def _run(self):
        while not self.cancel.is_set():
            job=self.work.get()
            if job is None:return
            try:
                if not 0<=self.clock()-job.sample_ns<AGE:
                    raise ValueError('stale policy input')
                self.done.put_nowait(self.processor.step(job))
            except BaseException as err:
                self.done.put_nowait(err)
                return

    def submit(self,job):
        if self.pending is not None:raise RuntimeError('policy backlog')
        self.pending=job.now
        self.work.put_nowait(job)

    def poll(self,now):
        if self.pending is None:return None
        if now-self.pending>=CONTROL_LIMIT:raise ValueError('policy inference timeout')
        try:out=self.done.get_nowait()
        except queue.Empty:return None
        self.pending=None
        if isinstance(out,BaseException):raise out
        if not 0<=now-out.input_ns<AGE:raise ValueError('stale inference result')
        return out

    def close(self):
        self.cancel.set()
        try:self.work.put_nowait(None)
        except queue.Full:pass
        self.thread.join(.25)

class AsyncTrace:
    """No file, terminal or SSH I/O on the writer loop."""
    def __init__(self,sink):
        self.sink=sink
        self.buffer=queue.Queue(256)
        self.dropped=0
        self.failed=False
        self.thread=threading.Thread(target=self._run,name='fsm-log',daemon=True)
        self.thread.start()
    def _run(self):
        while True:
            item=self.buffer.get()
            if item is None:return
            try:self.sink(item)
            except Exception:self.failed=True
    def send(self,item):
        try:self.buffer.put_nowait(item)
        except queue.Full:self.dropped+=1
    def close(self):
        try:self.buffer.put(None,timeout=.25)
        except queue.Full:return
        self.thread.join(.5)
