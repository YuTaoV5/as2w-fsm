"""State-dependent reference and wheel response; receives no terrain parameters."""
import numpy as np
import torch as T
# End stop distance, spring share, delayed impact relief, wheel resistance during
# tucking and roll, move limits in fold/roll, spring budget, tuck & roll timing.
BASE=np.array([.06,.59,0.,.35,.35,.058,.049,.77,0.,0.])
LOW=np.array([.022,.30,0.,.04,.05,.026,.028,.66,-.25,-.30])
HIGH=np.array([.118,.76,.52,.42,.42,.058,.049,.80,.23,.25])
class Adapt:
 def __init__(self,prm,ref,ctrl):
  x=np.broadcast_to(prm,(len(ref),10)).copy()
  self.x=x
  self.par=T.as_tensor(x,dtype=T.float32)
  self.phase=ctrl.phase
  self.c=ctrl
  self.filt=T.zeros_like(ctrl.age)
 def gain(self,u):
  u[:,15:18]=self.x[:,:3];u[:,18]=1
  phase=self.c.phase.numpy()
  u[:,7]=np.where(phase==0,self.x[:,3],np.where(phase<5,self.x[:,4],.35))
  u[:,6]=np.where(phase<5,self.x[:,7],.77)
 def correction(self):
  c=self.c
  # Delay or advance knee folding during a swing in proportion to the remaining error.
  active=c.phase<5
  lead=T.where(c.phase==0,self.par[:,8],self.par[:,9])
  alpha=T.sin(3.14159265*(c.age/c.duration).clamp(0.,1.))
  c.nom[:,2::3]+=((lead*alpha*active)[:,None])*(c.flip(c.poses[c.phase])[:,2::3]-c.start[:,2::3])
 def rate(self,delta):
  c=self.c
  lim=T.where(c.phase==0,self.par[:,5],T.where(c.phase<5,self.par[:,6],.058))
  return T.maximum(-lim[:,None],T.minimum(lim[:,None],delta))

