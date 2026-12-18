#include <cerrno>
#include "bound_pad.hpp"
#include <fstream>
#include <chrono>
int main(){
 std::string id;std::ifstream("bound.id")>>id;
 cpro::BoundPad pad;
 if(!pad.open_pair(id)){puts("NO_BOUND_PAD no controller");return 0;}
 int live=0,quiet=0;
 for(int i=0;i<150;i++){
  cpro::BootFacts f;
  auto t=std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
  if(!pad.sample(f,t)){puts("sample unavailable");return 1;}
  live+=f.hid_live;quiet+=f.robot.centered&&!f.pad.keys;usleep(20000);
 }
 printf("bound=1 reports=%llu fresh=%d/150 neutral=%d/150\n",(unsigned long long)pad.reports,live,quiet);
 return live?0:1;
}
