// Simulation only. No robot interface. Stop before applying commands outside limits.
#include <mujoco/mujoco.h>
#include <algorithm>
#include <cmath>
#include <new>
using namespace std;
// Per-controller history only. Never own a model, a data buffer or a scene.
struct Memory {
 double speeds[64][12]{};
 double qbuf[16][12]{},vbuf[16][12]{},prev[12]{};
 double wind[4]{},gate=0.;
 int tick=0;
 int J[12],V[12],W[4];
 double lo[12],hi[12];
};

extern "C" Memory* bind_v12(int version, const mjModel* m, const mjData* d) {
 if (version != mjVERSION_HEADER || version != mj_version() || !m || !d ||
     m->nq != 23 || m->nv != 22 || m->nu != 16) return nullptr;
 auto h = new(std::nothrow) Memory{};
 if (!h) return nullptr;
 for (int j=0; j<16; ++j) {
  int a=m->actuator_trnid[2*j];
  if(a<=0 || a>=m->njnt || m->jnt_type[a]!=mjJNT_HINGE) {
   delete h;
   return nullptr;
  }
  if (j>=12) {
   h->W[j-12]=m->jnt_dofadr[a];
   continue;
  }
  h->J[j]=m->jnt_qposadr[a]; h->V[j]=m->jnt_dofadr[a];
  h->lo[j]=m->jnt_range[2*a]; h->hi[j]=m->jnt_range[2*a+1];
  for (int t=0;t<16;++t) {
   h->qbuf[t][j]=d->qpos[h->J[j]];
   h->vbuf[t][j]=d->qvel[h->V[j]];
  }
 }
 return h;
}

extern "C" void release_v12(Memory* memory) { delete memory; }

extern "C" void advance_v12(Memory* memory, const mjModel* m, mjData* d,
                             double* r, double* a, double* c, double* s, double* rec) {
  if(s[0])return;
  auto& h=*memory;
  auto& J=h.J; auto& V=h.V; auto& W=h.W;
  auto& lo=h.lo; auto& hi=h.hi;
  int lag=c[2];double kp=c[3],kd=c[4],bound=c[6];
  d->qfrc_applied[1]=c[5];
  s[6]=0;s[7]=1;
  for(int z=0;z<32;z++){
   // No terrain parameters or base coordinates enter feedback.
   double stage=c[9];
   double latch=stage==7?1.:stage==6?.67:0.;
   h.gate+=clamp(latch-h.gate,-.0125,.005);
   int now=h.tick%16,old=(h.tick+16-lag)%16;
   auto x=d->qpos;auto y=d->qvel;
   for(int j=0;j<12;j++){
    double b=j%3==2?40:30;
    double p=x[J[j]],w=y[V[j]];
    r[j]+=(z<lag?h.prev[j]:a[j])/32.;
    h.qbuf[now][j]=p;h.vbuf[now][j]=w;
    h.speeds[h.tick%64][j]=w;
    double w0=h.vbuf[old][j];
    double est=h.qbuf[old][j]+(lag*.00125+kd/kp)*w0;
    double reserve=min(.28,max(0.,(abs(w0)-.38)*.095));
    double eff=bound-reserve;
    // Predict opposing motion from delayed encoder velocity and its change.
    double acc=(w0-h.vbuf[(old+12)%16][j])/.005;
    double pred=clamp(acc,-450.,450.)*(lag*.00125);
    double err=r[j]-h.qbuf[old][j];
    double danger=err>0?max(0.,-pred):max(0.,pred);
    double target=clamp(clamp(r[j],est-eff*b/kp,est+eff*b/kp),lo[j],hi[j]);
    // Limit loading of a joint being driven *away* from its reference by a collision.
    // Use delayed measurements only, preserve braking near a hard stop.
    const double direction=err>=0 ? 1.:-1.;
    const double speed=-w0*direction;
    const double room=direction>0 ? h.qbuf[old][j]-lo[j] : hi[j]-h.qbuf[old][j];
    const double danger_gate=clamp((speed-.15)/.8,0.,1.)*clamp((room-.12)/.20,0.,1.);
    if(c[11]>0 && danger_gate>0. && danger>.18){
     const double expected=speed+min(3.,danger*c[11]);
     const double reserve_pos=(.91*b-kd*expected)/kp-lag*.00125*(speed+.5*danger);
     const double takeup=max(0.,direction*(target-h.qbuf[old][j])-max(0.,reserve_pos));
     target-=direction*danger_gate*min(.08,takeup);
    }
    // Proprioceptive end-stop spring. No contact labels or terrain oracle.
    const double sensed=h.qbuf[old][j], look=sensed+lag*.00125*w0;
    const double side=(look-lo[j]<hi[j]-look)?1.:-1.;
    const double gap=min(look-lo[j],hi[j]-look);
    if(c[15]>0 && gap<c[15]+.05){
     const double stop=clamp((c[15]-gap-.016*side*w0)/c[15],0.,1.);
     const double spring=c[16]*b*stop*stop*(3.-2.*stop)*min(1.,kp/110.);
     const double guard=look+side*spring/kp;
     const double pad=clamp((c[15]+.05-gap)/.05,0.,1.);
     if(stop>0. && side*(guard-target)>0.){
      const double restoring=est+side*eff*b/kp;
      const double safer=side>0?min(guard,restoring):max(guard,restoring);
      target=clamp(target+pad*(safer-target),lo[j],hi[j]);
     }
    }
    // If motion and position error oppose, reduce spring load on impact.
    if(c[17]>0. && gap>.08){
     const double sign=target>=look?1.:-1.;
     const double ext=max(0.,-sign*w0);
     const double incoming=max(0.,-sign*pred);
     const double squeeze=clamp((ext+.75*incoming-.6)/2.,0.,1.);
     const double cap=c[17]*squeeze*clamp((gap-.08)/.14,0.,1.);
     target-=cap*(target-look);
    }
    // Motor-local compliance candidate (simulation only). The tracking spring yields
    // during fast motion, while the measured-velocity damper stays active.
    // No post-PD force clipping. Check the actual output against the original limits.
    double plain=kp*(target-p)-kd*w;
    if(c[19]>0. && kp>0.){
     double speed_abs=abs(w);
     double blend=clamp((speed_abs-c[19])/(c[20]-c[19]),0.,1.);
     blend=blend*blend*(3.-2.*blend);
     double attenuation=clamp(speed_abs<=2.8 ? speed_abs/2.8 : (6.-speed_abs)/3.2,0.,1.);
     double brake=c[21]*attenuation;
     // Use opposing velocity and spring deflection, independently of applied torque.
     // Relax the tracking spring under load when motion opposes the tracking direction.
     if(c[22]>0.){
       double strain=abs(target-p)*kp/b;
       double oppose=clamp((-copysign(1.,target-p)*w-.18)/1.25,0.,1.);
       double load=clamp((strain-c[23])/.115,0.,1.);
       target-=c[22]*load*load*(3.-2.*load)*oppose*(target-p);
     }
     if(j%3==2 && c[24]>0.){
       double fast=clamp((speed_abs-3.)/2.0,0.,1.);
       brake+=c[24]*fast*fast*(3.-2.*fast);
     }
     double compliant=p-copysign(brake/kp,w);
     target=clamp(target+blend*(compliant-target),lo[j],hi[j]);
     rec[13]=max(rec[13],blend);
     rec[14]+=double(blend>0.)/800.;
     rec[15]=max(rec[15],abs(plain)/b);
    }
    double u=kp*(target-p)-kd*w;
    d->qfrc_applied[V[j]]=u;
    if(abs(u)/b>rec[5]){rec[5]=abs(u)/b;rec[6]=j;rec[7]=stage;rec[8]=h.tick/800.;}
    s[1]=max(s[1],abs(w));s[2]=max(s[2],abs(u)/b);
    s[3]=max({s[3],lo[j]-p,p-hi[j]});s[6]=max(s[6],abs(w));
    s[9]=max(s[9],abs(u));
   }
   for(int j=0;j<4;j++){
    double w=y[W[j]];
    if(stage>=6)h.wind[j]=clamp(h.wind[j]+.00125*clamp(w,-2.5,2.5),-1.7,1.7);
    else h.wind[j]*=.97;
    double u=-c[7]*w-h.gate*(c[10]*h.wind[j]+c[13]*tanh(w));
    
    if(c[18]>0. && abs(w)>5.){
     const double tail=abs(w)-5.;
     const double brake=c[7]*(5.+4.6*tanh(tail/4.6));
     u=-copysign(brake,w)-h.gate*(c[10]*h.wind[j]+c[13]*tanh(w))*clamp(1.-tail/4.,0.,1.);
    }
    if (c[18]>1.){
     // Lower rolling resistance at slow speed, keep the high-speed brake on.
     double fast=clamp((abs(w)-2.5)*.18,0.,1.);
     double kd_w=c[7]+(.35-c[7])*fast*fast*(3.-2.*fast);
     double rate=abs(w)>6.?copysign(6.+4.5*tanh((abs(w)-6.)/4.5),w):w;
     double hold=h.gate*(c[10]*h.wind[j]+c[13]*tanh(w))*clamp((10.-abs(w))*.20,0.,1.);
     u=-kd_w*rate-hold;
    }
    d->qfrc_applied[W[j]]=u;
    s[4]=max(s[4],abs(w));s[5]=max(s[5],abs(u)/4.);
   }
   if(s[3]>.010)s[0]=1;
   else if(s[1]>6)s[0]=2;
   else if(s[4]>15)s[0]=3;
   else if(s[2]>1)s[0]=4;
   else if(s[5]>1)s[0]=5;
   else if(!isfinite(x[2])||!isfinite(y[6])||d->warning[mjWARN_BADQACC].number)s[0]=6;
   if(s[0])break;
   mj_step(m,d);h.tick++;
   if(h.tick>=int(c[14])-1600){
    rec[0]=max(rec[0],hypot(y[0],y[1]));
    if(h.tick==int(c[14])-1600){rec[1]=x[0];rec[2]=x[1];}
    rec[3]=max(rec[3],hypot(x[0]-rec[1],x[1]-rec[2]));
    rec[4]=max(rec[4],sqrt(y[3]*y[3]+y[4]*y[4]+y[5]*y[5]));
   }
   double up=1-2*(x[4]*x[4]+x[5]*x[5]);
   s[10]=min(s[10],up);s[11]=max(s[11],up);
   if(up<=.96||x[2]<=.365)s[7]=0;
   for(int j=0;j<12;j++){
    double stand=j%3==0?(j%6==0?-.15:.15):j%3==1?.6:-1.2;
    if(abs(x[J[j]]-stand)>=.3||abs(y[V[j]])>=1)s[7]=0;
    s[1]=max(s[1],abs(y[V[j]]));s[3]=max({s[3],lo[j]-x[J[j]],x[J[j]]-hi[j]});
   }
   for(int j=0;j<4;j++)s[4]=max(s[4],abs(y[W[j]]));
   if(s[3]>.010||s[1]>6||s[4]>15){s[0]=s[3]>.010?1:s[1]>6?2:3;break;}
  }
  s[8]=h.tick/800.;
  if(s[0]==1||s[0]==2)for(int j=0;j<12;j++){
    double p=d->qpos[J[j]],w=d->qvel[V[j]];
    double val=s[0]==1?max(lo[j]-p,p-hi[j]):abs(w);
    if(val>rec[9]){rec[9]=val;rec[10]=j;rec[11]=p;rec[12]=w;}
  }
  if(s[0]==2){
   int j=int(rec[10]);
   for(int z=0;z<6;z++)rec[16+z]=h.speeds[(h.tick+64-(1<<z))%64][j];
   rec[22]=d->qfrc_applied[V[j]];
   rec[23]=d->qfrc_constraint[V[j]];
  }
  mju_copy(h.prev,a,12);
  if(c[8]&&!s[0])s[0]=7;
}
