"""A single factory PD up / stable stand / measured down cycle. No policy output."""
import hashlib, math, struct
from pathlib import Path
import numpy as np
from damping import require, SLOTS, PRONE

HERE=Path(__file__).resolve().parent
A=0x0100
X=0x0400
STAND=(.15,.60,-1.20,-.15,.60,-1.20)*2  # DDS FR, FL, RR, RL
DT=.002

def tables(up_path):
    down=HERE/'down_raw.txt'
    require(hashlib.sha256(down.read_bytes()).hexdigest()=='30a41b13a0bb247db2bab08f7751a66e2a41a5207044283d50a3d14d02faf89f','down SHA')
    require(hashlib.sha256(up_path.read_bytes()).hexdigest()=='c1977317b9d1f92abcd49e0137af1d51d88abeb7b422ad1faf8751518bb20bbe','up SHA')
    u=np.loadtxt(up_path,delimiter=',').reshape(131,3,4).transpose(0,2,1).copy()
    u[:,:,0]*=-1  # Legacy trajectory only. Raw sensors and targets both +1.
    u=u[:,[1,0,3,2]].reshape(131,12)
    d=np.loadtxt(down)
    require(d.shape==(334,13) and np.max(np.abs(u[0]-PRONE))<1e-4,'prone')
    require(np.max(abs(u[-1]-STAND))<.003 and np.max(abs(d[0,1:]-STAND))<1e-5,'standing')
    require(np.max(abs(d[-1,1:]-PRONE))<.1,'down end')
    def interp(t,q):
        return np.stack([np.interp(np.arange(0,t[-1]+1,2),t,v) for v in q.T],1)
    return interp(np.arange(131)*20,u),interp(d[:,0],d[:,1:])

def remote(raw):
    require(len(raw)==40,'RC size')
    h,k,*v=struct.unpack_from('<2sH5f',bytes(raw))
    require(h==b'\x55\x51' and all(abs(a)<=.05 for a in v),'RC header or stick')
    require(k in (0,A),'X' if k&X else 'unexpected key')
    return k

class Button:
    def __init__(self):
        self.neutral=self.press=self.released=None
        self.done=False
    def update(self,t,key):
        require(not self.done and key in (0,A),'already used or bad key')
        if self.neutral is None:
            require(key==0,'held button at startup')
            self.neutral=t
        if key==A:
            require(t-self.neutral>=.30 and self.released is None,'premature or second press')
            if self.press is None:self.press=t
            require(t-self.press<=1.5,'held too long')
        elif self.press is not None:
            if self.released is None:
                require(.025<=t-self.press<=1.5,'press duration')
                self.released=t
            self.done=t-self.released>=.30
        return self.done

class Pose:
    def __init__(self,up,down):
        self.up=up
        self.down=down
        self.start=None
        self.rest=None
        self.phase='READY'
        self.last=-1
    def begin_down(self,q,dq,upright,gyro):
        """Only after the FSM has qualified a quiet 300 ms stable stand."""
        require(self.phase=='READY' and self.start is None,'down already used')
        require(upright>.98 and gyro<.35 and max(abs(a-b) for a,b in zip(q,STAND))<.2
                and max(map(abs,dq[:12]))<.6 and max(map(abs,dq[12:]))<1.,'down entry')
        self.start=tuple(q[:12])
        self.phase='DOWN'
        self.last=5619
    def lower(self,elapsed_ms,q,dq,upright,gyro):
        require(self.phase in ('DOWN','DAMP'),'down phase')
        if elapsed_ms>=4340:
            require(self.phase=='DAMP' and upright>.97 and max(map(abs,dq))<1.
                    and max(abs(a-b) for a,b in zip(q,PRONE))<.2,'final rest')
            self.phase='END'
            return None
        return self.reference(5620+elapsed_ms,q,dq,upright,gyro)
    def reference(self,ms,q,dq,upright,gyro):
        require(0<=ms and ms>self.last and (ms-self.last)<=20,'motion tick')
        self.last=ms
        require(upright>.92 and gyro<2.0 and max(map(abs,dq[:12]))<7.,'attitude or leg speed')
        require(max(map(abs,dq[12:]))<6.,'unexpected wheel motion')
        if self.start is None:
            require(ms<10 and max(abs(a-b) for a,b in zip(q,PRONE))<.2,'pose entry')
            self.start=tuple(q[:12])
        if ms<2620:
            self.phase='GETUP'
            v=self.up[min(ms//2,len(self.up)-1)]
            f=min(1.,ms/500.)
            target=tuple(a+(b-a)*f for a,b in zip(self.start,v))
        elif ms<5620:
            self.phase='STAND'
            target=STAND
            stable=(upright>.98 and gyro<.35 and max(abs(a-b) for a,b in zip(q,STAND))<.20
                    and max(map(abs,dq[:12]))<.6 and max(map(abs,dq[12:]))<1.)
            if not stable:self.rest=None
            elif self.rest is None:self.rest=ms
        elif ms<8960:
            if self.phase=='STAND':
                require(self.rest is not None and ms-self.rest>=300,'stand not settled')
            self.phase='DOWN'
            target=self.down[min((ms-5620)//2,len(self.down)-1)]
        elif ms<9960:
            require(max(abs(a-b) for a,b in zip(q,PRONE))<.24 and upright>.97,'did not lie down')
            self.phase='DAMP'
            return None
        else:
            self.phase='END'
            return None
        require(all(math.isfinite(v) and abs(v-a)<(.29 if i%3!=2 else .38)
                    for i,(v,a) in enumerate(zip(target,q))),'position tracking')
        return target
