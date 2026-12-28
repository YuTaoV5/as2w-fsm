"""SIM_ONLY, no device bindings. HIM342 state/action interpolation using local signals only."""
import numpy as np, math
def fk(q):
    # Same model FK indicator as D04.setup4. Not a ground-height measurement.
    hip,th,ca=q[:12].reshape(4,3).T
    h=hip*np.array([-1.,1.,-1.,1.])
    return float(np.mean(np.abs(.212*(np.cos(th)+np.cos(th+ca))*np.cos(h)+.1054*np.sin(h)))+.086)
class Transition:
    """One instance per episode; all heads see the same executed-action history."""
    def __init__(self,high,stable,slow,variant):
        self.dwell=16
        self.coast=.90
        if variant not in ('raw','hard','pp5'):raise ValueError(variant)
        self.yaw_scale=.78
        self.h,self.l,self.s=high,stable,slow
        self.mode=variant
        self.reset()

    def reset(self):
        self.h.reset()
        self.smooth_wz=self.pitch=self.w=self.hlift=0.
        self.normticks=self.clear=self.enter=self.since=self.mode_count=0
        self.settling=False
        self.keep=0
        self.wh=0.;self.zt=0;self.restore_episode=False
        self.rise=0
        self.desc=self.former=self.active=False
        self.prev=np.zeros(16)

    def action(self,parts,cmd,default):
        gyro,g,q,dq=parts
        cmd=np.asarray(cmd,dtype=np.float64)
        if not np.isfinite(np.concatenate((*parts,cmd,default))).all(): raise ValueError("invalid sensor/command")
        mode=self.mode
        pitch=math.degrees(math.asin(np.clip(g[0],-1.,1.)))
        self.pitch+=.36*(pitch-self.pitch)
        def infer(agent):
            a=agent.sess.run(None,{agent.inp:x})[0][0].astype(np.float64)
            if a.shape!=(16,) or not np.isfinite(a).all() or abs(a).max()>=100.:raise ValueError("bad action")
            return a
        prevw,prevh=self.w,self.hlift
        descending=(self.active or prevw>.02) and cmd[0]>.05
        rising=self.pitch<-6 and cmd[0]>.08
        if rising:self.rise=self.dwell
        if self.rise:
            rising=cmd[0]>.08 and self.pitch<2.
            self.rise-=1
        if descending and mode!='raw':
            self.smooth_wz+=.21*(self.yaw_scale*cmd[2]-self.smooth_wz)
        elif rising and mode!='raw':
            self.smooth_wz+=.12*(.40*cmd[2]-self.smooth_wz)
        else:self.smooth_wz=cmd[2]
        requested=cmd.copy();requested[2]=self.smooth_wz
        x=self.h.obs.build(parts,requested).astype(np.float32)
        if x.shape!=(1,342) or not np.array_equal(x[0,41:57],self.prev.astype('f')):raise RuntimeError("shared history")
        high=infer(self.h)
        if mode!='raw':
            sig=self.pitch
            if not self.active:
                self.enter=self.enter+1 if sig>4.5 and cmd[0]>.08 else 0
                if self.enter>=2:
                    self.active=True;self.clear=0;self.since=0;self.mode_count+=1
                    if prevw==0.:self.desc=cmd[0]<.51
            if self.active:
                self.since+=1
                settled=abs(sig)<3. and abs(gyro[1])<.6 and abs(gyro[0])<.6
                self.clear=self.clear+1 if settled else 0
                if self.clear>=16 and self.since>=24:
                    self.active=False;self.enter=0;self.mode_count+=1
        low=infer(self.s if self.desc else self.l) if self.active or prevw>0 else high
        gap=low-high
        if mode=='hard':
            self.w=float(self.active)
        else:
            dw=min(.10 if self.active else .045,.045/(.25*abs(gap[:12]).max()+1.e-10),
                   1.6/(10*abs(gap[12:]).max()+1.e-10))
            self.w=min(1.,max(0.,prevw+(dw if self.active else -dw)))
        mixed=(1-self.w)*high+self.w*low
        posture=fk(q+default)
        if mode!='raw':
            if abs(self.pitch)>7: self.former=True
            quiet=abs(self.pitch)<2.7 and abs(g[1])<.060 and max(abs(gyro))<.48 and abs(cmd[1])<.055 and abs(cmd[2])<.10 and max(abs(dq[:12]))<3. and np.ptp(q[2:12:3])<.48 and not self.active
            self.normticks=(self.normticks+1) if quiet else 0
            wants=self.former and self.normticks>=12 and posture<.432
            if posture>.433:self.former=False
            goal=.44 if wants else 0.
            rate=min(.035 if wants else .08,.024/(.25*max(abs(mixed[:12]))+1.e-9))
            self.hlift=goal if mode=='hard' else prevh+float(np.clip(goal-prevh,-rate,rate))
        prevz=self.wh
        if self.hlift>0.:self.restore_episode=True
        if self.restore_episode and mode!='raw':
            stationary=quiet and max(abs(cmd))<.001 and posture>.415 and max(abs(dq[12:]))<1.5
            self.zt=(self.zt+1) if stationary else 0
            goal=self.coast if self.zt>=16 else 0.
            rate=min(.05 if goal else .20,1.6/(10*max(abs(mixed[12:]))+1.e-9))
            self.wh=prevz+float(np.clip(goal-prevz,-rate,rate))
            if max(abs(cmd))>.01 and self.wh==0. and self.hlift==0.:self.restore_episode=False
        def weighted(w,l,z):
            a=(1-w)*high+w*low
            a[:12]*=1.-l
            a[12:]*=1.-z
            return a
        a=weighted(self.w,self.hlift,self.wh)
        change=a-weighted(prevw,prevh,prevz)
        # Per-frame transition smoother; affects only weight-change frames.
        if mode=='pp5' and (self.w!=prevw or self.hlift!=prevh or self.wh!=prevz or self.settling):
            da=a-self.prev
            gain=min(1.,.080/(.25*max(abs(da[:12]))+1.e-10),3.5/(10*max(abs(da[12:]))+1.e-10))
            self.settling=gain<1.
            if gain<1.:a=self.prev+gain*da
        if self.pitch< -15. or (rising and abs(cmd[2])>.01) or self.w>0 or prevw>0 or self.hlift>0 or prevh>0:
            self.keep=16
        else:self.keep=max(0,self.keep-1)
        if mode!='raw' and self.keep:
            step=a[:12]-self.prev[:12]
            norm=max(abs(step))
            if norm>4*.20:a[:12]=self.prev[:12]+step*min(1.,.20/(.25*norm+1.e-10))
        if not np.isfinite(a).all() or np.max(abs(a))>=100.:raise RuntimeError("bad executed action")
        self.h.obs.set_last_action(a)
        self.prev=a.copy()
        return a,np.array([self.w,float(self.active),abs(prevw-self.w),.25*np.max(abs(change[:12])),
            10*np.max(abs(change[12:])),posture,pitch,self.hlift])

def targets(action,default,flags):
    """Convert the executed shared-history action to simulated position/velocity targets."""
    leg=default.copy()
    leg[:12]+=np.asarray(flags['leg_scale'])*action[:12]
    wheel=np.zeros(16)
    wheel[12:]=flags['vel_scale']*action[12:]
    return leg,wheel
