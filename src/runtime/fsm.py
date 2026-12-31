"""Sensor-only supervisor. A session deadline requests a controlled finish."""
import json
import numpy as np
from policy import Flat,Flip,Mode2,FACTORY,factory_plan,STAND,stand,R,ORDER,AS,C,G
GR=C['glide_return_v2']
RISE_READY=np.asarray(R['default_joint_pos'])[ORDER][:12]
RISE_WINDOW=json.loads((AS/'risev64m23000/runtime/entry_exit.json').read_bytes())['nominal_suite']['handoff_window_s']
if RISE_WINDOW != [4.,5.]:
    raise ValueError('unreviewed rise transfer window')

A,B,X,Y=256,512,1024,2048
L1,R1=2,1
REAR=L1|B
FLIP=L1|R1|Y
AUTO=C['flat_flip_v1']
if AUTO!=dict(hold_frames=50,stopped_frames=15,return_frames=20,stand_frames=15,
              timeout_s=2.,require_held=True,allow_direct=False,
              stand_leg_kp=200.,stand_leg_kd=4.,stand_wheel_kp=0.,stand_wheel_kd=.5):
    raise ValueError('unreviewed flat flip contract')

def y_ready(x):
    return x.up>.965 and max(abs(x.dq))<1.

def settled(x):
    return (x.up>.98 and max(abs(x.q[:12]-STAND))<.2 and max(abs(x.dq[:12]))<.6
            and max(abs(x.dq[12:]))<1. and max(abs(x.gyro))<.35)

def decode(raw):
    import struct
    if len(raw)!=40:raise ValueError('remote length')
    header,keys,lx,rx,ry,trigger,ly=struct.unpack_from('<2sH5f',bytes(raw))
    v=np.array([ly,-lx,-rx,ry,trigger])
    if header!=b'\x55\x51' or not np.isfinite(v).all() or max(abs(v))>1.5:raise ValueError('remote')
    return keys,np.where(abs(v)<=.05,0,np.clip(v,-1,1))

class Machine:
    def remote_tick(self,x,raw,stamp):
        try:
            keys,axes=decode(raw)
        except Exception:
            self.stop('invalid factory remote')
            return None
        return self.tick(x,keys,axes,stamp)

    def __init__(self,nets):
        self.state='WAIT'
        self.nets=nets
        self.fault=''
        self.count=self.quiet=self.stable=self.keys=self.arm=0
        self.last=None
        self.actor=None
        self.events=[]
        self.stand_profile=stand()
        self.chord=False
        self.finishing=self.lower_ready=False
        self.post_flip=self.finish_since=self.rise_start=None
        self.glide_target=self.land_since=self.upright_since=None
        self.glide_info=None
        self.land_timeout=False
        self.land_event=None
        self.y_pulse=False
        self.rc_fresh=True
        self.auto_since=None
        self.auto_stage=None
        self.auto_stable=self.braked=0
        self.flip_status=None
        self.flat_lock=False

    def cancel_auto(self,reason):
        if self.auto_since is not None or (self.state=='FLAT' and self.arm):
            self.flip_status='cancel_'+reason
            self.auto_since=self.auto_stage=None
            self.arm=self.auto_stable=self.braked=0
            self.chord=False
            self.flat_lock=True

    def y_return(self,x,auto=False):
        # One transition for a manual Y and for an already qualified request.
        # Never synthesize DDS keys or assume that a request has succeeded.
        if self.state!='FLAT' or not y_ready(x):return None
        self.enter('RETURN',x)
        if auto:
            self.auto_since=self.last
            self.auto_stage=self.flip_status='auto_y'
            self.auto_stable=0
        return stand(self.start,55,2)

    def flat_request(self,x,keys,prev,neutral):
        both=L1|R1
        if not keys:self.flat_lock=False
        if self.finishing or self.flat_lock:
            self.arm=self.braked=0
            self.chord=False
            return None
        if keys!=FLIP:
            self.arm=self.braked=0
            # A short Y press may be retried while both shoulders stay held.
            # No partial count survives the release.
            self.chord=bool(keys in (L1,R1,both) and
                            (not prev or (self.chord and (keys==prev or
                             (keys==both and prev in (L1,R1,FLIP))))))
            return None
        if not neutral or not self.chord or not (prev==both or (prev==FLIP and self.arm)):
            self.cancel_auto('input')
            self.chord=False
            return None
        self.arm+=1
        self.braked=self.braked+1 if self.arm>1 and y_ready(x) and max(abs(x.gyro))<.35 else 0
        self.flip_status='flat_braking'
        if self.arm<AUTO['hold_frames']:return None
        if self.braked>=AUTO['stopped_frames']:
            plan=self.y_return(x,auto=True)
            if plan is not None:return plan
        self.cancel_auto('y_rejected')
        return None

    def veto_unpublished_flip(self,x):
        # Only the worker can rewind, and only before the first target left it.
        if self.state!='FLIP' or self.count!=0 or self.actor.k!=1:
            raise ValueError('invalid first target veto')
        self.enter('STAND',x)
        self.stand_profile=stand()
        self.flip_status='cancel_before_publish'
    def disconnect_wait(self):
        if self.state!='WAIT':raise ValueError('remote lost outside WAIT')
        self.keys=self.quiet=self.arm=self.count=self.stable=0
        self.chord=False
        self.last=None
    def request_finish(self):
        self.cancel_auto('finish')
        self.finishing=True
        self.arm=0
        self.chord=False
    def enter(self,name,x):
        if name=='RETURN':
            self.return_gains={'LAND':(40.,1.,1.),'PREP':(200.,4.,.5)}.get(self.state,(55.,2.,.5))
        self.events.append([self.state,name,self.count])
        self.state=name
        self.count=self.quiet=self.stable=self.arm=0
        self.actor=None
        self.chord=False
        self.finish_since=None
        key=name.lower()
        if name in ('RISE','GLIDE','LAND'):self.actor=Mode2(self.nets[key],key)
        if name in ('PREP','STOP','STAND'):
            self.land_since=self.glide_target=self.glide_info=None
            self.land_timeout=False
        if name=='RISE':
            self.rise_start=self.last
            self.upright_since=None
        if name=='GLIDE':
            self.rolling=[]
            self.park_distance=self.park_filter=0.
            self.glide_stamp=self.last
            self.glide_target=None
        if name=='FLAT':
            self.actor=Flat(self.nets[key])
            self.flat_lock=False
            self.braked=0
        if name=='FLIP':self.actor=Flip(self.nets[key])
        if name=='GETUP':self.prone=x.q[:12].copy()
        if name=='RETURN':self.start=x.q[:12].copy()
    def stop(self,why):
        if self.state!='STOP':
            self.cancel_auto('fault')
            self.enter('STOP',None)
            self.fault=why
    def tick(self,x,keys,axes,stamp):
        if self.state=='STOP':return None
        try:
            if keys&X:raise ValueError('X')
            if self.last is not None and not 0<stamp-self.last<=.05:raise ValueError('stale')
            self.last=stamp
            if not np.isfinite(stamp) or axes.shape!=(5,) or not np.isfinite(axes).all() or max(abs(axes))>1:raise ValueError('invalid input')
            neutral=not axes.any()
            prev=self.keys
            self.keys=keys
            self.land_event=None
            # Consume one fresh, standalone Y edge, including a sub-policy pulse.
            y_edge=self.y_pulse or (keys==Y and not (prev&Y))
            self.y_pulse=False
            if self.state in ('RISE','GLIDE') and self.rc_fresh and y_edge and self.land_since is None:
                self.land_since=stamp
                self.land_event='requested'
                self.land_timeout=False
            self.flip_status=None
            if self.auto_since is not None:
                if keys!=FLIP or not neutral or self.finishing:self.cancel_auto('input')
                elif stamp-self.auto_since>=AUTO['timeout_s']:self.cancel_auto('timeout')
                elif self.state not in ('RETURN','STAND'):self.cancel_auto('route')
            ready=self.quiet>=15 and neutral
            self.quiet=min(15,self.quiet+1) if not keys and neutral else 0
            self.count+=1
            if self.state=='WAIT':
                if self.finishing:return None
                if not (ready and keys==A and not prev):return None
                if not (x.up>.97 and max(abs(x.q[:12]-FACTORY[0]))<.2 and max(abs(x.dq))<1.):return None
                self.enter('GETUP',x)
            if self.state=='GETUP':
                if x.up<.80:raise ValueError('stand trajectory tilt')
                if self.count<131:return factory_plan(self.prone,self.count+1)
                self.enter('SETTLE',x)
            if self.state=='SETTLE':
                if x.up<.90 or self.count>250:raise ValueError('stand did not settle')
                ok=(x.up>.98 and max(abs(x.q[:12]-STAND))<.2 and max(abs(x.dq[:12]))<.6
                    and max(abs(x.dq[12:]))<1. and not keys and neutral)
                self.stable=self.stable+1 if ok else 0
                if self.stable>=15:
                    self.enter('STAND',x)
                    self.stable=self.quiet=15
                return stand()
            if self.state=='RETURN':
                if x.up<.90:raise ValueError('return tilt')
                u=min(1,self.count/AUTO['return_frames'])
                a=u*u*(3-2*u)
                if u>=1:
                    self.stand_profile=stand()
                    if self.auto_since is not None:
                        if self.auto_stage!='auto_y':self.cancel_auto('route')
                        else:self.auto_stage=self.flip_status='auto_settling'
                    self.enter('STAND',x)
                p,d,w=self.return_gains
                return stand(self.start+(STAND-self.start)*a,p+(200-p)*a,d+(4-d)*a,w+(.5-w)*a)
            if self.state=='STAND' and self.auto_since is not None:
                if x.up<.90:raise ValueError('stand tilt')
                if self.auto_stage!='auto_settling' or self.post_flip is not None:
                    self.cancel_auto('route')
                    return self.stand_profile
                self.auto_stable=self.auto_stable+1 if settled(x) else 0
                self.stable=self.auto_stable
                if self.auto_stable<AUTO['stand_frames']:return self.stand_profile
                self.auto_since=self.auto_stage=None
                self.auto_stable=0
                self.flip_status='auto_y_complete'
                self.enter('FLIP',x)
            if self.state=='STAND':
                if x.up<.90:raise ValueError('stand tilt')
                ok=x.up>.97 and max(abs(x.dq[:12]))<.6 and max(abs(x.dq[12:]))<1 and max(abs(x.q[:12]-STAND))<.2
                self.stable=self.stable+1 if ok else 0
                # DR199 exits at 55/2. Ramp to the common STAND gains after settling.
                if self.post_flip is not None:
                    if self.stable>=15:
                        self.post_flip+=1
                        u=self.post_flip/20.
                        a=u*u*(3-2*u)
                        self.stand_profile=stand(STAND,55+145*a,2+2*a)
                        if self.post_flip==20:
                            self.post_flip=None
                            self.quiet=self.stable=0
                    return self.stand_profile
                # A fresh hold after a quiet period. A held return key cannot start it.
                if not self.finishing:
                    if ok and neutral and keys==Y and self.stable>=15:
                        if not prev and ready:self.finish_since=stamp
                        if self.finish_since is not None and stamp-self.finish_since>=1.:
                            self.request_finish()
                    else:self.finish_since=None
                if self.finishing:
                    rest=ok and x.up>.98 and max(abs(x.gyro))<.35 and neutral and not keys
                    if not rest:self.finish_since=None
                    elif prev or self.finish_since is None:self.finish_since=stamp
                    self.lower_ready=bool(rest and self.stable>=15 and stamp-self.finish_since>=.30)
                    return self.stand_profile
                if self.stable>=15 and neutral:
                    if ready and not prev and keys==B:self.enter('FLAT',x)
                    elif keys==REAR and ((prev==L1 and self.chord) or (not prev and ready)):
                        self.enter('PREP',x)
                    elif keys==FLIP and prev==(L1|R1) and self.chord:
                        self.arm=1
                    elif keys==FLIP and prev==FLIP and self.arm:
                        self.arm+=1
                        if self.arm>=AUTO['hold_frames']:self.enter('FLIP',x)
                    else:self.arm=0
                else:self.arm=0
                if self.state=='STAND':
                    self.chord=bool(keys in (L1,R1,L1|R1) and neutral and
                                    ((not prev and ready) or (self.chord and (prev==keys or
                                     (prev in (L1,R1) and keys==(L1|R1))))))
                    return self.stand_profile
            if self.state=='FLAT':
                if x.up<.7:raise ValueError('flat tilt')
                if ready and (keys==Y or (self.finishing and not keys)) and not prev:
                    plan=self.y_return(x)
                    if plan is not None:return plan
                plan=self.flat_request(x,keys,prev,neutral)
                if plan is not None:return plan
                lo,hi=self.actor.bounds
                gain=1.0 if keys==R1 else 0.70
                self.flat_cmd=axes[:3]*np.where(axes[:3]<0,-lo,hi)*gain
                if self.finishing or keys==FLIP:self.flat_cmd.fill(0.)
                return self.actor.step(x,self.flat_cmd)
            if self.state=='PREP':
                if self.finishing and x.up>=.96:
                    self.enter('RETURN',x)
                    return stand(self.start)
                if x.up<.96 or not neutral or keys not in (0,L1,B,REAR):raise ValueError('prep invalid')
                if self.count>=100:raise ValueError('prep unsettled')
                u=min(1.,self.count/30.)
                ok=u==1 and x.up>.97 and max(abs(x.dq))<1 and max(abs(x.q[:12]-RISE_READY))<.2
                self.stable=self.stable+1 if ok else 0
                if self.stable>=15:self.enter('RISE',x)
                else:return stand(STAND+(RISE_READY-STAND)*u*u*(3-2*u))
            if self.state=='RISE':
                self.stable=self.stable+1 if x.g[0]<-.90 and abs(x.g[1])<.30 else 0
                if self.count>=500:raise ValueError('rise timeout')
                if self.rise_start is None:self.rise_start=stamp
                if not self.stable:self.upright_since=None
                elif self.upright_since is None:self.upright_since=stamp
                # R2 research transfer, distinct from the asset's nominal [4,5] evaluation.
                if (self.stable>=GR['stance_frames'] and stamp-self.upright_since>=GR['stance_s']-1e-8
                        and stamp-self.rise_start>=R['posture_guard_delay_s']-1e-8):
                    self.enter('GLIDE',x)
                else:return self.actor.step(x,None)
            if self.state=='GLIDE':
                if x.g[0]>-.5 or abs(x.g[1])>.6:raise ValueError('glide tilt')
                # Proprioceptive proxy only. Always evaluate true speed separately in simulation.
                # Opposite velocities must not cancel.
                dt=stamp-self.glide_stamp
                self.glide_stamp=stamp
                if self.land_since is not None and stamp-self.land_since>=GR['return_timeout_s']:
                    self.land_since=None
                    self.land_timeout=True
                    self.land_event='timeout'
                if self.land_timeout and not axes[:3].any():self.land_timeout=False
                pending=self.land_since is not None or self.finishing
                drive=axes[:3]*[G['vx_limit'],G['vy_limit'],G['wz_limit']]
                if pending or self.land_timeout or not self.rc_fresh:drive.fill(0.)
                left,right=x.dq[14:]
                yaw=abs(float(x.g@x.gyro))
                speed=.043*(left+right)
                # U longitudinal command only. No yaw hold, pose input or wheel overlay.
                if (self.rc_fresh and not drive.any() and self.count>=GR['park_delay_frames']
                        and yaw<.12 and abs(speed)<.30 and 0<dt<=.05):
                    limit=.08/.45
                    self.park_distance=float(np.clip(self.park_distance+speed*dt,-limit,limit))
                    self.park_filter+=dt/(.35+dt)*(self.park_distance-self.park_filter)
                    bound=min(.08,.005+.5*abs(self.park_distance))
                    drive[0]=np.clip(-.45*self.park_filter,-bound,bound)
                else:self.park_distance=self.park_filter=0.
                self.rolling=(self.rolling+[np.abs(x.dq[14:])])[-25:]
                rolling=float(np.max(np.mean(self.rolling,axis=0))*.086)
                reason=('radio' if not self.rc_fresh else 'driving' if not pending and (axes[0] or axes[2])
                        else 'posture' if x.g[0]>=-.96 else 'wheel' if max(abs(left),abs(right))>=1.5
                        else 'rolling' if len(self.rolling)<25 or rolling>.02 else 'rotation'
                        if yaw>.03 or max(abs(x.gyro))>=.7 else '')
                self.stable=0 if reason else self.stable+1
                self.glide_info=dict(pending=pending,block=reason or 'dwell',vx=float(drive[0]),
                                     wz=float(drive[2]),rear=[float(left),float(right)],yaw=yaw,
                                     rolling=rolling,expired=self.land_timeout)
                if pending and self.glide_target is not None and self.stable>=GR['stop_frames']:
                    self.enter('LAND',x)
                    self.actor.seed_land(self.glide_target)
                    self.land_event='landing'
                    self.land_since=self.glide_target=self.glide_info=None
                else:
                    self.glide_target=self.actor.step(x,drive)
                    return self.glide_target
            if self.state=='LAND':
                if self.count>=500:raise ValueError('landing timeout')
                if self.actor.latched and self.count>=150 and x.up>.96 and max(abs(x.dq[12:]))<2:
                    self.enter('RETURN',x)
                    return stand(self.start,40,1,1)
                return self.actor.step(x,None)
            if self.state=='FLIP':
                if self.actor.k>=186:
                    if x.up<.96 or max(abs(x.dq[:12]))>1. or max(abs(x.dq[12:]))>2.:raise ValueError('DR199 exit unstable')
                    self.stand_profile=stand(STAND,55,2)
                    self.post_flip=0
                    self.enter('STAND',x)
                    return self.stand_profile
                return self.actor.step(x)
            raise RuntimeError('invalid state')
        except Exception as e:
            self.stop(str(e))
            return None
