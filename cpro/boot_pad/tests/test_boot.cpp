#include "boot_control.hpp"
#include <cassert>
#include <cstdio>
using namespace cpro;
using P=BootPhase;
using I=Intent;
struct Case {
    BootControl c;
    BootFacts f;
    Status& r=f.robot;
    int64_t now=0;
    int counts[7]={};
    Case(){
        r.owner=Owner::AI;
        r.fresh=r.stationary=r.centered=r.connected=r.exclusive=r.no_writer=true;
        r.preflight=r.healthy=true;
        f.pad.connected=f.link_ok=f.trusted=f.hid_live=f.level=true;
        f.stand_down_permitted=f.writer_ready=true;
        f.device_session=1;
        f.health.grade=DataHealth::Grade::Ok;
    }
    I step(){auto q=c.step(now,f);now+=20;++counts[int(q)];return q;}
    void wait(int n){while(n-->0)assert(step()==I::None);}
    void down(){for(auto& q:r.calf)q=-2.7f;r.ai_damping=true;}
    void start(){
        down();wait(101);assert(step()==I::ReleaseAI);
        r.owner=Owner::None;r.modes_zero=true;
        wait(100);assert(step()==I::StartPassive);
        assert(!c.pad_enabled());
        r.owner=Owner::Low;r.no_writer=false;r.low_passive=true;r.ai_damping=false;
        wait(2);assert(c.pad_enabled());
    }
    void lock(){assert(step()==I::Inhibit);assert(c.phase()==P::Locked);assert(!c.pad_enabled());}
};
int main(){
 {Case x;x.f.pad.connected=false;x.wait(3000);assert(x.c.phase()==P::Factory);
  x.f.pad.connected=true;x.wait(50);assert(x.step()==I::FactoryStandDown);
  x.r.stationary=false;x.f.ack_down=true;x.wait(1);x.f.ack_down=false;x.wait(100);
  x.down();x.r.stationary=true;x.wait(49);x.r.calf[0]=-1;x.wait(1);x.down();
  x.wait(50);assert(x.step()==I::ReleaseAI);assert(x.counts[int(I::FactoryStandDown)]==1);
  x.r.owner=Owner::None;x.r.modes_zero=true;x.wait(90);x.r.modes_zero=false;x.wait(10);
  x.r.modes_zero=true;x.wait(100);assert(x.step()==I::StartPassive);
  x.r.owner=Owner::Low;x.r.no_writer=false;x.r.low_passive=true;x.wait(1);assert(x.c.pad_enabled());
  x.f.pad.connected=false;x.lock();x.f.pad.connected=true;x.lock();}
 {Case x;x.start();assert(!x.counts[int(I::FactoryStandDown)]);
  x.f.pad.keys=768;x.wait(100);assert(x.step()==I::StopLow);assert(!x.c.pad_enabled());
  x.f.pad.keys=0;x.r.no_writer=true;x.r.modes_zero=true;x.r.owner=Owner::None;x.wait(100);
  assert(x.step()==I::SelectAI);x.r.owner=Owner::AI;x.r.ai_damping=true;x.wait(300);
  assert(x.c.phase()==P::ManualFactory);x.f.pad.connected=false;x.wait(1);
  assert(x.c.phase()==P::Factory);}
 for(int i=0;i<17;i++){
  Case x;
  switch(i){
    case 0:x.f.trusted=false;break;case 1:x.f.link_ok=false;break;
    case 2:x.f.hid_live=false;break;case 3:x.f.device_session=0;break;
    case 4:x.r.fresh=false;break;case 5:x.r.owner=Owner::Unknown;break;
    case 6:x.r.stationary=false;break;case 7:x.f.level=false;break;
    case 8:x.r.no_writer=false;break;case 9:x.r.exclusive=false;break;
    case 10:x.f.writer_ready=false;break;case 11:x.f.pad.keys=768;break;
    case 12:x.f.pad.axes[3]=255;break;case 13:x.f.pad.axes[0]=0;break;
    case 14:x.r.owner=Owner::None;break;case 15:x.f.stand_down_permitted=false;break;
    case 16:x.f.health.grade=DataHealth::Grade::Degraded;break;
  }
  x.wait(500);assert(!x.c.pad_enabled());
 }
 for(int i=0;i<8;i++){
  Case x;x.wait(50);assert(x.step()==I::FactoryStandDown);
  switch(i){
   case 0:x.f.pad.connected=false;break;case 1:x.f.device_session++;break;
   case 2:x.r.emergency=true;break;case 3:x.f.rpc_failed=true;break;
   case 4:x.r.owner=Owner::Low;break;case 5:x.f.pad.keys=1;break;
   case 6:x.now+=100;break;case 7:x.down();x.wait(600);break;
  }
  x.lock();
 }
 {Case x;x.down();x.wait(101);assert(x.step()==I::ReleaseAI);
  x.r.no_writer=false;x.lock();}
 {Case x;x.down();x.wait(101);assert(x.step()==I::ReleaseAI);
  x.r.owner=Owner::None;x.r.modes_zero=true;x.wait(100);assert(x.step()==I::StartPassive);
  x.r.owner=Owner::Low;x.r.no_writer=false;x.r.low_passive=false;x.lock();}
 {Case x;x.down();x.r.no_writer=false;x.r.sole_factory_writer=true;
  x.wait(101);assert(x.step()==I::ReleaseAI);x.wait(25);
  x.r.owner=Owner::None;x.r.sole_factory_writer=false;x.r.no_writer=true;
  x.r.modes_zero=true;x.wait(100);assert(x.step()==I::StartPassive);}
 {Case x;x.down();x.r.no_writer=false;x.wait(300);assert(!x.c.pad_enabled());}
 {Case x;x.down();x.r.sole_factory_writer=true;x.lock();}
 {Case x;x.down();x.r.no_writer=false;x.r.sole_factory_writer=true;
  x.wait(101);assert(x.step()==I::ReleaseAI);x.r.owner=Owner::None;
  x.r.sole_factory_writer=false;x.r.modes_zero=true;x.lock();}
 {Case x;x.start();x.f.pad.keys=768;x.wait(100);assert(x.step()==I::StopLow);
  x.f.pad.keys=0;x.r.no_writer=true;x.r.owner=Owner::None;x.r.modes_zero=true;
  x.wait(100);assert(x.step()==I::SelectAI);x.r.owner=Owner::AI;
  x.r.no_writer=false;x.r.ai_damping=true;x.r.sole_factory_writer=true;x.wait(3);
  x.f.pad.keys=768;x.wait(100);assert(x.step()==I::ReleaseAI);x.wait(10);
  x.r.owner=Owner::None;x.r.sole_factory_writer=false;x.r.no_writer=true;
  x.wait(101);x.f.pad.keys=256;x.wait(3);x.f.pad.keys=0;x.wait(100);assert(x.step()==I::StartPassive);}
 puts("boot transition tests PASS (34 scenarios)");
}

