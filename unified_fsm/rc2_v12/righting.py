"""AS2W simulation only: mirrored residual PPO + state-dependent righting."""
import torch as T, torch.nn as nn
def clip(x,b):return T.maximum(T.minimum(x,b),-b)
def smooth(x):return x.clamp(0.,1.).square()*(3-2*x.clamp(0.,1.))
def network(out):
 a=nn.Sequential(nn.Linear(82,192),nn.ELU(),nn.Linear(192,128),nn.ELU(),nn.Linear(128,out))
 nn.init.orthogonal_(a[-1].weight,.015)
 nn.init.zeros_(a[-1].bias)
 return a
def gravity(q):
 w,x,y,z=q[:,3:7].unbind(1)
 return T.stack((2*(w*y-x*z),-2*(w*x+y*z),2*(x*x+y*y)-1),1)
class Controller:
 def __init__(self,q,v,J,V,W,lo,hi,cap,dt=.04):
  self.q=q;self.v=v;self.J=J;self.V=V;self.W=W;self.lo=lo;self.hi=hi;self.cap=cap;self.dt=dt
  self.limit=.049;self.relax=.68;self.dev=q.device;self.n=len(q)
  def arr(x):return q.new_tensor(x)
  self.stand=arr([-.15,.6,-1.2,.15,.6,-1.2]*2)
  self.static=arr([0.,0.,.115]*4)
  self.fold=arr([-.16,1.35,-2.48,.16,1.35,-2.48]*2)
  # 0 folded, 1 side, 2-4 righting, 5 rise, 6 settle, 7 hold
  self.poses=T.stack([self.fold,arr([-.55,2.65,-1.5,.20,.95,-1.85]*2),
   arr([-.51,1.83,-1.87,-.05,1.72,-1.35]*2),arr([.57,3.19,-1.12,.42,-.60,-1.97]*2),
   arr([.55,3.22,-1.15,-.28,3.2,-2.09]*2),self.stand,self.stand,self.stand])
  self.poses[2:5]=arr([[-0.3727189004421234, 1.3250350952148438, -2.1500797271728516, -0.15153975784778595, 0.6628826260566711, -1.799271821975708], [0.5660831332206726, 2.7820558547973633, -1.1862834692001343, -0.2679862976074219, -0.26434341073036194, -2.2115018367767334], [0.6156832575798035, 3.2957706451416016, -0.9956620931625366, -0.6210569143295288, 3.0984339714050293, -1.9736151695251465]]).repeat(1,2)
  self.min_dur=arr([1.40,2.76,1.2,1.8,2.7,1.56,.60,1.])
  self.perm=T.tensor([3,4,5,0,1,2,9,10,11,6,7,8],device=q.device)
  self.sign=arr([-1,1,1]*4);self.wp=T.tensor([1,0,3,2],device=q.device)
  self.eye=T.eye(8,device=q.device)
  self.rsign=arr([1,-1,1]);self.gsign=arr([-1,1,-1])
  self.kp_table=arr([200,164,155,155,155,200,200,50.])
  self.g=gravity(q)
  up=-self.g[:,2]
  self.mirror=self.g[:,1:2]<0
  self.phase=T.where(up>.74,0,T.where(up<-.30,2,1)).long()
  self.age=T.zeros_like(up);self.retry=T.zeros_like(up);self.quiet=T.zeros_like(up)
  self.start=q[:,J].clone();self.last=T.zeros_like(self.start)
  self.init=self.start.clone();self.prevgoal=self.start.clone()
  self.debounce=T.zeros_like(up);self.exhausted=up.bool()&False
 def flip(self,x):return T.where(self.mirror,x[:,self.perm]*self.sign,x)
 def observe(self,ref):
  g=self.g=gravity(self.q);up=-g[:,2]
  p=self.phase;t=self.age
  j=self.q[:,self.J];v=self.v[:,self.V];w=self.v[:,self.W];gyro=self.v[:,3:6]
  self.pos=j;self.vel=v
  goal=self.flip(self.poses[p])
  duration=T.maximum(self.min_dur[p],(goal-self.start).abs().amax(1)*.92)
  a=(t/duration).clamp(0,1)
  self.nom=self.start+(goal-self.start)*smooth(a[:,None])
  self.duration=duration
  self.devmax=(j-self.stand).abs().amax(1)
  self.speed=v.abs().amax(1);self.omega=gyro.norm(dim=1)
  self.up=up
  return T.cat([T.where(self.mirror,g*self.rsign,g),T.where(self.mirror,gyro*self.gsign,gyro)*.4,
   (self.flip(j)-self.fold)*.6,self.flip(v)*.25,T.where(self.mirror,w[:,self.wp],w)*.1,
   self.flip(ref-j),self.last,self.flip(goal-j)*.6,self.eye[p],a[:,None],self.retry[:,None]*.5,
   (t-duration).clamp(0,1)[:,None],self.mirror.float()],1).clamp(-4,4)
 def command(self,ref,action,k):
  p=self.phase;t=self.age
  fade=T.where(p==7,1.,T.where(p==6,smooth((t-.12)/.76),0.))[:,None]
  power=self.kp_table[p,None]-150*fade*(p==6)[:,None]
  power=power*min(1.,(k+1)/6.)
  damping=5.-3*fade
  residual=.85*self.last+.15*action.tanh()
  taper=T.where((p==0)|(p==5),1.-.85*smooth((t-self.duration+.35)/.62),1.)
  goal=self.nom+self.flip(residual)*.32*(1-fade)*taper[:,None]+self.static*fade
  goal=goal.clamp(self.lo+.155,self.hi-.155)
  bound=.79*self.cap/(power.clamp(min=150))*(1+fade)
  goal=self.pos+clip(goal-self.pos,bound)
  lim=T.where(((p==0)&(self.up<.94))|(p==1)|(p==3)|(p==4),self.limit,.058)
  delta=clip(goal-ref,lim[:,None])
  self.rough=(residual-self.last).square().mean(1)
  self.last=residual
  return delta,power,damping
 def transition(self,ref):
  p=self.phase;u=self.up;t=self.age;d=self.duration
  quiet=(self.omega<.6)&(self.speed<1.2)
  settled=(u>.96)&(self.devmax<.27)&quiet
  dev=(self.pos-self.fold).abs().amax(1)
  feasible=(dev<self.relax)&(self.pos[:,2::3].amax(1)<-1.74)&(self.pos[:,1::3].amin(1)>.64)&(u>.94)&(t>d+.16)
  tucked=(u>.80)&quiet&((dev<.37)|feasible)
  self.quiet=T.where(T.where(p==0,tucked,settled),self.quiet+self.dt,0.)
  nxt=p.clone()
  nxt=T.where((p==0)&(t>=d)&(self.quiet>=.12),5,nxt)
  nxt=T.where((p==1)&(t>=d),T.where(u<.17,2,0),nxt)
  nxt=T.where((p==0)&(t>1.04)&(u<.32)&quiet,2,nxt)
  nxt=T.where((p>=2)&(p<=4)&(t>=d+.20),T.where((p==4)|(u>.74),0,p+1),nxt)
  near=(u>.965)&(self.devmax<.30)&quiet&(t>d+.68)
  nxt=T.where((p==5)&(t>=d)&((self.quiet>=.24)|near),6,nxt)
  nxt=T.where((p==6)&(t>.94)&(u>.94),7,nxt)
  bad=(u<.76)|(self.devmax>.41)
  self.debounce=T.where(bad,self.debounce+self.dt,0.)
  restart=((p==0)&(nxt==2))|((p==0)&(t>d+.90)&(nxt==0))|((p==5)&(t>d+1.4)&(nxt==5))|((p>=6)&(self.debounce>.16))|((p==6)&(t>2.))
  self.exhausted|=restart&(self.retry>=2)
  self.retry=(self.retry+restart.float()).clamp(max=2)
  nxt=T.where(restart,T.where(u>.74,0,2),nxt)
  self.mirror=T.where((restart|((p==1)&(nxt==2)))[:,None],(self.g[:,1:2]<0)^(self.retry[:,None]>1),self.mirror)
  change=(nxt!=p)|restart
  self.age=T.where(change,0.,self.age+self.dt)
  self.quiet.masked_fill_(change,0.)
  self.debounce.masked_fill_(change,0.)
  self.last=T.where(restart[:,None],0.,self.last)
  self.start=T.where(change[:,None],ref,self.start)
  self.phase=nxt

