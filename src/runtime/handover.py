"""r06 HG Python IDL adapter. No DDS initialization or mode changes."""
import hashlib,json
import math
import numpy as np
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_ as new_cmd
from unitree_sdk2py.utils.crc import CRC
from policy import C, CONTRACT, SLOTS, AS
from net import ROOT,verify
from fsm import Machine, X
from sdk_read import decode_state,state_crc
from hg_command import command_crc
F32_MAX=float(np.finfo('f').max)

def check_assets():
    if verify()!=CONTRACT:raise ValueError('changed policy')
    deploy_pin=json.loads((ROOT/'assets.json').read_bytes())['flat/params/deploy.yaml']
    for file,digest in {
        'flat/exported/policy.onnx':'86072186e56beaeb964f182f3492f741b4ddad2e09608400c17f4a53272234d0',
        'flat/params/deploy.yaml':deploy_pin,
        'unitree58_measured.map':'f33fcae4d72e353efdb3d9b727b131fa72965890b9c5f97be14b1d58c3de598c'
    }.items():
        if hashlib.sha256((AS/file).read_bytes()).hexdigest()!=digest:
            raise ValueError(file)
    if C!=CONTRACT['actual_runtime_flags'] or C['state_sign']!=[1]*16 or C['target_sign']!=[1]*16:
        raise ValueError('runtime flags')

class Interlock:
    def __init__(self,coalesce=False):
        self.last=None
        self.fault=None
        self.coalesce=coalesce
        self.repeats=0
        self.raw=None
        self.last_arrival=None
        self.remote=None
    def observe(self,msg,stamp,now,crc):
        if self.fault:raise RuntimeError(self.fault)
        try:
            if not 0<=now-stamp<=.025:raise ValueError('state age')
            if self.last_arrival is not None and not stamp>self.last_arrival:
                raise ValueError('arrival order')
            if state_crc(msg,crc)!=msg.crc:raise ValueError('CRC')
            x,(keys,axes)=decode_state(msg)
            if keys&X:raise ValueError('X')
            mode=msg.motor_state[0].mode
            if self.last:
                t,i,m=self.last
                # Raw HG input watchdog only. The field control clock has its
                # own deadline and must never be used to timestamp feedback.
                if not 0<stamp-t<=.025:raise ValueError('gap')
                if mode!=m:raise ValueError('mode change')
                delta=(msg.tick-i)&0xffffffff
                if self.coalesce and delta==0:
                    # CRC, motor faults, IMU, RC and X were all checked above.
                    # No second control update or watchdog renewal for the same tick.
                    if bytes(msg.wireless_remote)!=self.raw:raise ValueError('conflicting RC')
                    self.repeats+=1
                    self.last_arrival=stamp
                    return None
                if not 0<delta<0x80000000:raise ValueError('tick')
            self.raw=bytes(msg.wireless_remote)
            self.remote=(keys,axes)
            self.last_arrival=stamp
            self.last=(stamp,msg.tick,mode)
            return x
        except Exception as err:
            self.fault=str(err) or 'invalid frame'
            raise

def encode(plan,x,machine,crc):
    if machine!=2 or plan is None:raise ValueError('no valid target')
    msg=new_cmd()
    msg.mode_machine=machine
    msg.mode_pr=0
    if len(msg.motor_cmd)!=35:raise ValueError('HG slots')
    if plan.hold is not None and (np.shape(plan.hold)!=(4,) or not np.isfinite(plan.hold).all()):
        raise ValueError('invalid brake')
    for i,slot in enumerate(SLOTS):
        m=msg.motor_cmd[int(slot)]
        m.mode=1
        m.q=float(plan.target[i]) if i<12 else 0.
        m.dq=0. if i<12 else float(plan.target[i])
        m.tau=0.
        m.kp=float(plan.kp[i])
        m.kd=float(plan.kd[i])
        if i>=12 and plan.hold is not None:
            # Same shortest-path position error as Plan.torque, including encoder wraps.
            delta=(plan.hold[i-12]-x.q[i]+np.pi)%(2*np.pi)-np.pi
            m.q=float(x.q[i]+delta)
            m.kp=float(C['actions']['JointVelocityAction']['brake_hold_kp'])
        if min(m.kp,m.kd)<0 or not all(math.isfinite(v) and abs(v)<F32_MAX for v in (m.q,m.dq,m.kp,m.kd)):
            raise ValueError('nonfinite or negative gain')
    msg.crc=command_crc(msg,crc)
    return msg

class Session:
    """One local session. Caller provides fresh HG samples. No queued/replayed inputs."""
    def __init__(self,nets,*,coalesce=False):
        check_assets()
        self.fsm=Machine(nets)
        self.lock=Interlock(coalesce)
        self.crc=CRC()
        self.last_step=None
        self.pending=set()
    def ingest(self,msg,stamp,now):
        try:
            x=self.lock.observe(msg,stamp,now,self.crc)
            if x is None:return None
            keys,axes=self.lock.remote
            if self.fsm.auto_since is not None and (keys!=self.fsm.keys or axes.any()):
                self.fsm.cancel_auto('interrupted')
            if self.last_step is not None and stamp-self.last_step<C['step_dt']-1e-9:
                self.pending.add(keys)
                if keys!=self.fsm.keys and self.fsm.arm:
                    self.fsm.arm=0
                if len(self.pending)>1 and self.pending-{0,keys}:
                    self.fsm.quiet=0
                    self.fsm.chord=False
                return None
            if self.pending-{0,keys,self.fsm.keys}:
                self.fsm.quiet=0
                self.fsm.chord=False
            self.pending.clear()
            return self.policy_step(x,keys,axes,stamp,msg.mode_machine)
        except Exception as e:
            self.fsm.stop(str(e))
            raise

    def policy_step(self,x,keys,axes,stamp,machine):
        """One 50 Hz update on an already validated sensor snapshot."""
        try:
            self.last_step=stamp
            plan=self.fsm.tick(x,keys,axes,stamp)
            if self.fsm.fault:raise RuntimeError(self.fsm.fault)
            if plan is None:return None
            packet=encode(plan,x,machine,self.crc)
            # A wheel angle from the previous brake must never be servoed on return.
            if self.fsm.state in ('RETURN','STAND'):
                for slot in SLOTS[12:]:
                    m=packet.motor_cmd[int(slot)]
                    if plan.hold is not None or (m.kp,m.dq,m.tau)!=(0.,0.,0.):
                        raise ValueError('wheel target on return')
            return packet
        except Exception as e:
            self.fsm.stop(str(e))
            raise
