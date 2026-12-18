#include <array>
#include <cerrno>
#include <thread>
#include <chrono>
#include <fstream>
#include "bound_pad.hpp"
#include "low_read.hpp"
#include "nic_gate.hpp"
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/robot/as2/sport/sport_client.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>
#include <ifaddrs.h>
#include <arpa/inet.h>
using namespace cpro;
using namespace std::chrono;
int64_t micros(){return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();}
bool net(){
 ifaddrs* all=nullptr;if(getifaddrs(&all))return false;
 int matches=0;bool ok=false;
 for(auto p=all;p;p=p->ifa_next){
  if(!p->ifa_addr||p->ifa_addr->sa_family!=AF_INET)continue;
  auto ip=ntohl(reinterpret_cast<sockaddr_in*>(p->ifa_addr)->sin_addr.s_addr);
  if((ip>>8)==0xc0a87b){
   ++matches;
   int carrier=0;
   std::ifstream("/sys/class/net/eth1/carrier")>>carrier;
   ok=!strcmp(p->ifa_name,"eth1")&&carrier==1&&ip==0xc0a87b64;
  }
 }
 freeifaddrs(all);return matches==1&&ok;
}
struct Mode{bool ai=false,damping=false;int64_t ts=-1;};
int main(int argc,char**argv){
 setbuf(stdout,nullptr);
 std::string id;std::ifstream(argc==2?argv[1]:"bound.id")>>id;
 BoundPad pad;
 if(!pad.open_pair(id)){puts("Factory only: no bound pad; no DDS initialization");return 0;}
 for(int i=0;i<11;i++){
    if(!net()){puts("network gate closed");return 2;}
    std::this_thread::sleep_for(milliseconds(100));
 }
 unitree::robot::ChannelFactory::Instance()->Init(0,"eth1");
 Latest inbox;
 std::atomic<int> rejected{0},received{0},cmds{0};
 unitree::robot::ChannelSubscriber<Low> rx("rt/lowstate");
 unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowCmd_> other("rt/lowcmd");
 rx.InitChannel([&](const void* data){
   auto t=micros();auto& s=*static_cast<const Low*>(data);
   if(good(s)){inbox.publish(s,t);++received;}else ++rejected;
 },1);
 other.InitChannel([&](const void*){++cmds;},1);
 std::atomic<bool> stop{false},link{false};
 Mode m;std::mutex mu;
 std::thread queries([&]{
   try{
    unitree::robot::as2::SportClient sport;
    unitree::robot::b2::MotionSwitcherClient sw;
    sport.SetTimeout(.5f);sw.SetTimeout(.5f);sport.Init();sw.Init();
    while(!stop){
      Mode z;z.ts=micros();link=net();
      std::string form,name;std::map<std::string,std::string> v;
      z.ai=link&&sw.CheckMode(form,name)==0&&name=="ai";
      z.damping=z.ai&&sport.GetState(v)==0&&v["fsm_name"]=="ai_damping"&&v["process_state"]=="active";
      {std::lock_guard<std::mutex> l(mu);m=z;}
      std::this_thread::sleep_for(milliseconds(300));
    }
   }catch(...){link=false;}
 });
 BootControl actual,preview;
 DataHealth health;
 int actual_intents=0;int live=0,ok=0,quiet=0,ai=0,down=0,blocked=0,projected=0,iterations=0;
 auto start=micros();auto next=steady_clock::now();
 bool first=false;
 for(;iterations<600;){
   next+=milliseconds(20);std::this_thread::sleep_until(next);
   ++iterations;
   auto x=inbox.read();auto now=micros();
   BootFacts f;
   if(!pad.sample(f,now/1000)){puts("pad disconnected");blocked++;break;}
   if(!x.ts)continue;
   if(!first){first=true;next=steady_clock::now();}
   Mode z;{std::lock_guard<std::mutex> l(mu);z=m;}
   f.link_ok=link.load();
   f.health=health.observe(now,x.s.tick(),true,now-x.ts);
   auto& r=f.robot;
   r.fresh=z.ts>0&&now>=z.ts&&now-z.ts<800000;
   r.owner=z.ai&&r.fresh?Owner::AI:Owner::Unknown;r.ai_damping=z.damping&&r.fresh;
   r.stationary=true;r.healthy=f.health.ok();r.modes_zero=true;
   auto& imu=x.s.imu_state();auto& q=imu.quaternion();
   f.level=(q[1]*q[1]+q[2]*q[2])<.0076f;
   for(auto w:imu.gyroscope())r.stationary&=std::abs(w)<.12;
   for(int j=0;j<16;++j){
     auto& a=x.s.motor_state()[j];r.modes_zero&=a.mode()==0;
     r.stationary&=std::abs(a.dq())<(j<12?.3:.5);
     if(j<12&&j%3==2)r.calf[j/3]=a.q();
   }
   r.no_writer=cmds.load()==0&&now-start>=2000000;
   // Never assert a real lease, a passed hardware preflight or a ready writer.
   if(actual.step(now/1000,f)!=Intent::None||actual.pad_enabled()){++actual_intents;blocked++;break;}
   live+=f.hid_live;ok+=f.health.ok();quiet+=r.centered&&!f.pad.keys;
   ai+=r.owner==Owner::AI;down+=r.ai_damping&&r.prone()&&f.level;
   // Counterfactual core has no actuator adapter. Stop at first intent.
   // Simulation only: pretend independent source verification succeeded.
   // No production path may infer identity from a topic, a mode or rate.
   if(now-start<2000000)continue;
   r.sole_factory_writer=!r.no_writer&&r.owner==Owner::AI;
   r.exclusive=r.preflight=f.writer_ready=true;
   auto proposal=preview.step(now/1000,f);
   if(proposal!=Intent::None){
       if(proposal==Intent::ReleaseAI){projected++;puts("preview only: already prone, would request ReleaseAI; no RPC");}
       else {blocked++;puts("preview inhibited");}
       break;
   }
 }
 stop=true;queries.join();other.CloseChannel();rx.CloseChannel();
 printf("samples=%d valid=%d reject=%d cmd_observed=%d hid_fresh=%d health_ok=%d neutral=%d ai=%d prone_damping=%d projected=%d blocked=%d actual_intents=%d\n",iterations,received.load(),rejected.load(),cmds.load(),live,ok,quiet,ai,down,projected,blocked,actual_intents);
 return blocked||!projected?3:0;
}
