#pragma once
#include <cstdint>
namespace cpro {
// Monotonic microseconds. Skip expired deadlines instead of replaying a backlog.
struct Cadence {
    int64_t period, next, skipped=0;
    void advance(int64_t finish){
        next+=period;
        if(finish>=next){
            auto n=(finish-next)/period+1;
            skipped+=n;
            next+=n*period;
        }
    }
};
// Data progress is independent of receive activity. A fault requires an explicit new session.
struct Stream {
    enum Health {Waiting, Fresh, Degraded, Lost};
    int64_t changed=-1, last=-1, start=-1;
    uint32_t tick=0;
    bool lost=false;
    Health observe(int64_t now,uint32_t k,bool committed){
        if(start<0)start=now;
        if(now<last || now-(changed<0?start:changed)>=50000)lost=true;
        last=now;
        if(lost)return Lost;
        if(committed){
            uint32_t d=k-tick;
            if(changed>=0 && d>=0x80000000u){lost=true;return Lost;}
            if(changed<0 || d){changed=now;tick=k;}
        }
        if(changed<0)return Waiting;
        return now-changed>=10000?Degraded:Fresh;
    }
};
}
