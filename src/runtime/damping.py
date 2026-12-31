"""AS2-W stationary passive cycle only. No policies, no positioning, no DDS setup."""
import hashlib, math, struct
from pathlib import Path
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_ as blank
from unitree_sdk2py.utils.crc import CRC
MS=1000000
AGE=20*MS
SLOTS=(3,4,5,0,1,2,9,10,11,6,7,8,13,12,15,14)
MAP_SHA='f33fcae4d72e353efdb3d9b727b131fa72965890b9c5f97be14b1d58c3de598c'
# Prone reference from 20261119 in DDS order, legacy tape converted once.
PRONE=(-.56248,1.01905,-2.76224,.57393,.98415,-2.76113,-.55604,1.01784,-2.75298,.57342,.96849,-2.74711)
def require(ok,reason):
    if not ok: raise RuntimeError(reason)
def audit(path):
    data=Path(path).read_bytes()
    require(hashlib.sha256(data).hexdigest()==MAP_SHA,'map SHA')
    require([r.split()[1:] for r in data.decode().splitlines()]==[[str(i),'1','0'] for i in SLOTS],'sign/offset')
    return 'HIP FRAME: map hip sign=1, raw state sign=1, raw target sign=1'

def check(st):
    require(st.mode_machine==2 and st.mode_pr==0 and len(st.motor_state)==35,'AS2W HG')
    require(len(st.wireless_remote)==40,'remote length')
    h,k,*axes=struct.unpack_from('<2sH5f',bytes(st.wireless_remote))
    require(h==b'\x55\x51' and not k and all(abs(a)<=.05 for a in axes),'nonneutral or missing remote')
    w,x,y,z=st.imu_state.quaternion
    require(abs(w*w+x*x+y*y+z*z-1)<.04 and 1-2*(x*x+y*y)>.97,'prone tilt')
    require(all(abs(v)<.45 for v in st.imu_state.gyroscope),'gyro')
    motors=st.motor_state[:16]
    require(all(m.mode in (0,1) and m.motorstate==0 and math.isfinite(m.q)
                and math.isfinite(m.tau_est) and abs(m.dq)<1. for m in motors),'motor fault/speed')
    require(all(abs(m.q-ref)<.2 for m,ref in zip(motors,PRONE)),'not prone')
    return sum(m.mode for m in motors)

class Cycle:
    def __init__(self):
        self.begin=self.ack=self.ramp=self.hold=self.last=None
        self.closed=False
        self.stage='OFF'
        self.crc=CRC()
    def advance(self,t,n):
        require(not self.closed,'already stopped')
        try:
            if self.begin is None:
                require(n==0,'expected disabled feedback before wake')
                self.begin=t
            if self.last is not None:
                require(0<t-self.last<AGE,'timing')
            self.last=t
            if self.ramp is None:
                require(t-self.begin<=2000*MS,'FOC timeout')
                if n!=16:self.ack=None
                elif self.ack is None:self.ack=t
                if t-self.begin<500*MS or self.ack is None or t-self.ack<200*MS:
                    self.stage='ZERO'
                    return 0.
                self.ramp=t
            require(n==16,'FOC loss')
            if t-self.ramp<1000*MS:
                self.stage='RAMP'
                return 3.*(t-self.ramp)/1e9
            if self.hold is None:self.hold=t
            if t-self.hold<3000*MS:
                self.stage='DAMP'
                return 3.
            self.closed=True
            self.stage='OFF'
            return None
        except BaseException:
            self.closed=True
            raise
    def step(self,st,t):
        try:
            kd=self.advance(t,check(st))
            if kd is None:return None
            cmd=blank()
            cmd.mode_machine=2
            for i in SLOTS:
                m=cmd.motor_cmd[i]
                m.mode=1
                m.q=st.motor_state[i].q
                m.kd=kd
            require(len(cmd.motor_cmd)==35 and cmd.mode_pr==0 and not any(cmd.reserve),'format')
            for i,m in enumerate(cmd.motor_cmd):
                require(m.mode==int(i<16) and m.dq==m.tau==m.kp==m.reserve==0 and
                        m.q==(st.motor_state[i].q if i<16 else 0.) and
                        0.<=m.kd<=3. and m.kd==(kd if i<16 else 0.),'forbidden target')
            cmd.crc=self.crc.Crc(cmd)
            return cmd
        except BaseException:
            self.closed=True
            raise
