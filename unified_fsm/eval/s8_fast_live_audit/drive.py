"""SIM ONLY. These guards require local drive feedback and cannot be sent as LowCmd."""
import numpy as np
lo=np.array([-.785,-2,-2.7677]*2+[-.785,-1.3,-2.7677]*2)
hi=np.array([.785,3.492,-.8133]*2+[.785,4.19,-.8133]*2)
cap=np.array([30.,30.,40.]*4+[4.]*4)
slew=np.array([1.5]*12+[.35]*4) # Nm per 1.25ms
class Drive:
 def __init__(self):
  self.u=np.zeros(16)
  self.ref=None
  self.sign=np.zeros(16)
  self.flips=np.zeros((64,16))
  self.n=self.hot=0
  self.fault=''
 def monitor(self,q,v,tau):
  if self.fault:return
  if not all(np.isfinite(z).all() for z in (q,v,tau)):self.fault='invalid';return
  sign=np.where(abs(v)>1,np.sign(v),self.sign)
  self.flips[self.n%64]=sign*self.sign<0
  self.sign=sign
  self.n+=1
  self.hot=self.hot+1 if np.maximum(tau*v,0).sum()>300 else 0
  if max(abs(v[:12]))>6 or max(abs(v[12:]))>15:self.fault='speed'
  elif self.hot>=8:self.fault='power'
  elif self.flips.sum(0).max()>=5:self.fault='oscillation'
  elif (q[:12]<lo-.002).any() or (q[:12]>hi+.002).any():
   floor=lo.copy()
   if getattr(self,'unload',False) and hasattr(self,'initial'):floor[2::3]=np.clip(self.initial[2:12:3],lo[2::3]-.008,lo[2::3])
   if (q[:12]<floor-.002).any() or (q[:12]>hi+.002).any():self.fault='limit'
 def step(self,q,v,cmd):
  if self.ref is None:self.initial=q.copy()
  self.monitor(q,v,self.u)
  if self.fault:return np.zeros(16)
  target,kp,kd=cmd
  if not np.isfinite(target).all() or not np.isfinite([kp,kd]).all():
   self.fault='invalid';return np.zeros(16)
  if self.ref is None:self.ref=q[:12].copy();self.initial=q.copy()
  else:self.ref+=np.clip(np.clip(target[:12],lo+.20,hi-.20)-self.ref,-.0021875,.0021875)
  # local damping, no delayed velocity in torque path
  leg=kp*(self.ref-q[:12])-kd*v[:12]
  leg=np.where(q[:12]<lo+.015,np.maximum(leg,0),leg)
  leg=np.where(q[:12]>hi-.015,np.minimum(leg,0),leg)
  if getattr(self,'unload',False):
   leg[2::3]=np.maximum(leg[2::3],np.clip(250*(lo[2::3]+.070-q[2:12:3])-5*v[2:12:3],0,min(14,(self.n-1)*1.0)))
  demand=np.r_[leg,-.55*v[12:]]
  self.u+=np.clip(np.clip(demand,-cap,cap)-self.u,-slew,slew)
  return self.u.copy()
