#include <initializer_list>
#include "pad_gate.hpp"
#include <cassert>
#include <cstdio>
int main(){
  for(int scenario=0;scenario<9;scenario++){
    cpro::PadGate g;
    int axes[]={128,127,128,0,0,127};
    int events=0;
    for(int t=0;t<=5000;t+=10){
      unsigned k=t<100?0:t<150?256:768;
      if(scenario==1)k=768;
      if(scenario==2&&t==900)k|=2;
      if(scenario==3&&t==900)axes[5]=255;
      if(scenario==4&&t==900)axes[3]=127;
      if(scenario==5&&t>=900&&t<=1000)continue;
      if(scenario==6&&t>=2100)k=0;
      if(scenario==7&&t>=2500&&t<2700)k=0;
      events+=g.pulse(t,scenario!=8||t!=900,k,axes);
    }
    assert(events==(scenario==0?1:scenario==7?2:0));
  }
  puts("pad gate 9/9 PASS");
}
