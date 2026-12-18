#include "guard.hpp"
#include <cassert>
#include <cstdio>
using namespace cpro;
int main(){
  for(int i=0;i<14;i++){
    Guard g; Status s;
    s.fresh=s.exclusive=s.healthy=s.connected=s.centered=s.stationary=s.preflight=true;
    for(float &q:s.calf) q=-2.75f;
    bool low=i==1;
    s.owner=low?Owner::Low:Owner::AI; s.no_writer=s.ai_damping=!low; s.low_passive=low;
    s.chord=true;
    for(int t=0;t<2500;t+=20) assert(g.step(t,s)==Request::Wait);
    s.chord=false;assert(g.step(2500,s)==Request::Wait); s.chord=true;
    if(i==2)s.calf[0]=-1;
    if(i==3)s.connected=false;
    if(i==4)s.fresh=false;
    if(i==5)s.exclusive=false;
    if(i==6)s.centered=false;
    if(i==7)s.stationary=false;
    if(i==8)s.calf[2]=NAN;
    if(i==9)s.owner=Owner::Unknown;
    if(i==10)s.ai_damping=false;
    for(int t=2520;t<4520;t+=20) assert(g.step(t,s)==Request::Wait);
    auto r=g.step(4520,s);
    if(i>=2 && i<=10){assert(r==Request::Wait);continue;}
    assert(r==(low?Request::StopLow:Request::ReleaseAI));
    s.owner=Owner::None;s.no_writer=i!=11;s.modes_zero=i!=12;
    if(i==13){s.connected=false;assert(g.step(4540,s)==Request::Fault);continue;}
    for(int t=4540;t<6540;t+=20) assert(g.step(t,s)==Request::Wait);
    if(i>=11){
      for(int t=6540;t<=10520;t+=20) assert(g.step(t,s)==Request::Wait);
      assert(g.step(10540,s)==Request::Fault);continue;
    }
    assert(g.step(6540,s)==(low?Request::SelectAI:Request::StartLow));
    s.owner=low?Owner::AI:Owner::Low;s.no_writer=s.ai_damping=low;s.low_passive=!low;
    for(int t=6560;t<9600;t+=20) assert(g.step(t,s)==Request::Wait);
  }
  puts("14/14 guard cases passed (synthetic, no DDS)");
}
