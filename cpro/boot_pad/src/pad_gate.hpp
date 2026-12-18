#pragma once
#include <initializer_list>
#include <cstdint>
#include <cmath>
namespace cpro {
// Verified combination on this CPRO DualSense only. Raw bit 0 is KEY 304.
// No output or RPC. Reconnect requires a new full release.
struct PadGate {
    int64_t last=-1,start=-1;
    bool armed=false;
    bool pulse(int64_t now,bool connected,uint32_t keys,const int (&axes)[6]){
        const bool gap=last>=0 && (now<=last || now-last>50);
        last=now;
        bool neutral=true;
        for(int i: {0,1,2,5})neutral &= std::abs(axes[i]-127.5)<=10.2;
        neutral &= axes[3]>=0&&axes[3]<10&&axes[4]>=0&&axes[4]<10;
        if(gap||!connected||!neutral){armed=false;start=-1;return false;}
        if(!keys){armed=true;start=-1;return false;}
        constexpr unsigned pair=(1u<<8)|(1u<<9);
        if(keys & ~pair){armed=false;start=-1;return false;}
        if(keys!=pair||!armed){start=-1;return false;}
        if(start<0)start=now;
        if(now-start<2000)return false;
        armed=false;return true;
    }
};
}

