#pragma once
#include <cmath>
#include <cstdint>
namespace cpro {
enum class Owner { Unknown, AI, None, Low };
enum class Request { Wait, ReleaseAI, StartLow, StopLow, SelectAI, Fault };
struct Status {
    Owner owner=Owner::Unknown;
    // Set by adapter only after fresh CheckMode, writer ownership and health checks.
    bool fresh=false, stationary=false, centered=false, connected=false;
    bool ai_damping=false, exclusive=false, no_writer=false, modes_zero=false;
    bool low_passive=false, healthy=false, preflight=false;
    bool chord=false, emergency=false;
    // Only independent confirmation of a sole factory writer can set this.
    bool sole_factory_writer=false;
    bool factory_path() const {return owner==Owner::AI && (no_writer != sole_factory_writer);}
    float calf[4]={};
    bool prone() const {
        for (auto q:calf) if (!(q > -3.f && q < -2.4f)) return false;
        return stationary;
    }
};
// Pure decision logic, monotonic ms. One request per transaction stage.
// Only the supervisor can perform RPC. Unknown state never authorizes takeover.
class Guard {
    enum Stage { Idle, Releasing, Starting, Stopping, Selecting, Locked } state=Idle;
    int64_t last=-1, since=-1, deadline=0, clear=-1;
    bool armed=false;
    Owner initial=Owner::Unknown;
    Request fault(){state=Locked; return Request::Fault;}
public:
    Request step(int64_t now, const Status& s) {
        bool gap=last>=0 && (now<=last || now-last>50);
        last=now;
        if(state==Locked || s.emergency) return fault();
        bool valid=!gap && s.fresh && s.exclusive && s.healthy && s.connected &&
                   s.centered && s.prone() && s.preflight;
        if(state!=Idle){
            if(!valid || now>deadline || s.owner==Owner::Unknown) return fault();
            if(state==Releasing || state==Stopping){
                bool toLow=state==Releasing;
                if(s.owner==Owner::None && s.no_writer && !s.sole_factory_writer && s.modes_zero){
                    if(clear<0) clear=now;
                    if(now-clear>=2000){
                        state=toLow?Starting:Selecting;
                        deadline=now+5000;
                        return toLow?Request::StartLow:Request::SelectAI;
                    }
                } else {
                    clear=-1;
                    if(s.owner!=(toLow?Owner::AI:Owner::Low) && s.owner!=Owner::None)
                        return fault();
                }
            } else {
                if((state==Starting && s.owner==Owner::Low && s.low_passive && !s.no_writer) ||
                   (state==Selecting && s.factory_path() && s.ai_damping)){
                    state=Idle;
                } else if(s.owner!=Owner::None) return fault();
            }
            return Request::Wait;
        }
        bool ai=s.factory_path() && s.ai_damping;
        bool low=s.owner==Owner::Low && s.low_passive && !s.no_writer;
        if(!valid || !(ai||low)){armed=false;since=-1;return Request::Wait;}
        if(!s.chord){initial=s.owner;armed=true;since=-1;return Request::Wait;}
        if(initial!=s.owner){armed=false;since=-1;}
        if(!armed) return Request::Wait;
        if(since<0) since=now;
        if(now-since<2000) return Request::Wait;
        state=ai?Releasing:Stopping;
        armed=false; since=clear=-1; deadline=now+6000;
        return ai?Request::ReleaseAI:Request::StopLow;
    }
};
}
