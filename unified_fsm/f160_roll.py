"""F160 SIM_ONLY preconditioning. Only encoders and IMU are used."""
import numpy as np
import ctypes as C
FOLD=np.tile([0.,1.35,-2.50],4)
POSES=np.array([[-.51539,1.82964,-1.86889,-.05079,1.72358,-1.35083],
 [.69929,3.28019,-1.06578,.44195,-.62851,-1.96811],
 [.57237,3.39,-1.11663,-.29222,3.39,-2.09158]])
class Roll:
    def __init__(self):
        self.mode='BRAKE';self.t=self.age=self.quiet=self.attempt=0
        self.ref=None
    def move(self,mode,goal):
        self.mode=mode;self.start=self.ref.copy();self.goal=goal;self.t=0
        self.frames=max(40,int(np.ceil(1.5*max(abs(self.start-goal))/.032)))
    def tick(self,s,q,dq,g,w):
        if self.mode=='S8':return s.tick(q,dq,g,w)
        self.age+=1
        if not np.isfinite(np.r_[q,dq,g,w]).all() or self.age>1120:
            return None
        up=-g[2]
        still=max(abs(dq[:12]))<1.7 and np.linalg.norm(w)<1. and max(abs(dq[12:]))<4
        if self.mode=='BRAKE':
            if self.age==1 and up>.80 and still:
                self.mode='S8';return s.tick(q,dq,g,w)
            self.quiet=self.quiet+1 if still else 0
            if self.quiet>=6:
                if up>.80:
                    self.mode='S8';return s.tick(q,dq,g,w)
                self.ref=q[:12].copy();self.move('GATHER',FOLD)
            else:
                self.ref=q[:12].copy()
        if self.mode!='BRAKE':
            self.t+=1
            a=min(1.,self.t/self.frames)
            goal=self.start+(self.goal-self.start)*a*a*(3-2*a)
            bound=np.tile([.14,.14,.21],4)
            self.ref+=np.clip(np.clip(goal,q[:12]-bound,q[:12]+bound)-self.ref,-.032,.032)
            if self.t>=self.frames+16:
                if self.mode in ('GATHER','CENTER_F'):
                    if up>.82 and still:
                        self.mode='S8';return s.tick(q,dq,g,w)
                    if self.attempt>=2:return None
                    self.attempt+=1
                    self.seq=np.tile(POSES,(1,2))
                    if self.attempt==2:
                        self.seq=self.seq.reshape(3,2,2,3)[:,:,::-1,:].copy().reshape(3,12)
                        self.seq[:,::3]*=-1
                    self.index=0
                else:self.index+=1
                if self.index<3:self.move('BRACE_F%d'%self.index,self.seq[self.index])
                else:self.move('CENTER_F',FOLD)
        kp,kd=(0.,3.) if self.mode=='BRAKE' else (200.,5.)
        fn=s._lib.f160_ref
        fn.argtypes=[C.c_void_p,C.c_void_p,C.c_double,C.c_double];fn.restype=None
        fn(s._h,self.ref.ctypes.data,kp,kd)
        return dict(target=self.ref,phase=2,phase_name=self.mode,kp=kp,kd=kd,retry=self.attempt)
