#pragma once
#include <initializer_list>
#include "supervisor.hpp"

namespace cpro {
// Adapter facts must come from independent, fresh sources. No hardware I/O here.
struct BootFacts {
    Status robot{};
    PadFrame pad{};
    DataHealth::Report health{};
    bool link_ok=false, trusted=false, hid_live=false, level=false;
    bool stand_down_permitted=false; // factory stable standing, no conflicting task
    bool ack_down=false; // success for current StandDown, not a previous RPC
    bool rpc_failed=false, writer_ready=false;
    uint64_t device_session=0; // changes on every reconnect
};
enum class BootPhase { Factory, Qualify, Descending, Settling, Releasing,
                       Starting, Pad, Returning, Selecting, ManualFactory, Locked };
enum class Intent { None, FactoryStandDown, ReleaseAI, StartPassive,
                    StopLow, SelectAI, Inhibit };
class BootControl {
    BootPhase phase_=BootPhase::Factory;
    OwnershipSupervisor manual_;
    int64_t last_=-1,since_=-1,deadline_=-1;
    uint64_t session_=0;
    bool down_ack_=false;
    uint32_t releasing_keys_=0;
    Intent fail(){
        phase_=BootPhase::Locked;
        return Intent::Inhibit;
    }
    bool dwell(int64_t now,bool ok,int64_t duration){
        if(!ok){since_=-1;return false;}
        if(since_<0)since_=now;
        return now-since_>=duration;
    }
    static bool neutral(const PadFrame& p){
        if(p.keys)return false;
        for(int i:{0,1,2,5})if(p.axes[i]<118||p.axes[i]>137)return false;
        for(int i:{3,4})if(p.axes[i]<0||p.axes[i]>=10)return false;
        return true;
    }
public:
    BootPhase phase() const {return phase_;}
    bool pad_enabled() const {return phase_==BootPhase::Pad;}
    // Once inhibit is reached the active controller must execute its own safe stop.
    // Never switch authority or resume a previous target because of a disconnect.
    Intent step(int64_t now,const BootFacts& f){
        using P=BootPhase;
        const auto& r=f.robot;
        bool gap=last_>=0&&(now<=last_||now-last_>50);
        last_=now;
        if(phase_==P::Locked||r.emergency||f.rpc_failed)return fail();
        bool attached=f.pad.connected&&r.connected&&f.trusted&&f.hid_live&&f.device_session;
        bool healthy=!gap&&f.link_ok&&f.health.ok()&&r.fresh&&r.healthy&&r.exclusive&&
                     r.preflight&&f.writer_ready;
        bool quiet=neutral(f.pad)&&r.centered;
        bool factory=r.factory_path();
        if(r.sole_factory_writer && !factory)return fail();
        bool prone=r.prone()&&f.level;
        if(phase_==P::Factory||phase_==P::Qualify){
            if(!attached){
                phase_=P::Factory; since_=-1; session_=0;
                return Intent::None;
            }
            if(session_!=f.device_session){session_=f.device_session;since_=-1;}
            phase_=P::Qualify;
            // Do not act on motion, unknown mode, stale reports or a parked stick.
            if(!dwell(now,healthy&&quiet&&factory&&r.stationary&&f.level&&
               ((r.ai_damping&&prone)||(!r.ai_damping&&f.stand_down_permitted)),1000))
                return Intent::None;
            since_=-1;deadline_=now+12000;
            if(r.ai_damping){phase_=P::Settling;return Intent::None;}
            if(f.ack_down)return fail();
            phase_=P::Descending;down_ack_=false;
            return Intent::FactoryStandDown;
        }
        if(phase_==P::ManualFactory&&!f.pad.connected&&factory){
            manual_=OwnershipSupervisor{};phase_=P::Factory;session_=0;since_=-1;
            return Intent::None;
        }
        if(!attached||session_!=f.device_session||!healthy)return fail();
        if(phase_==P::Pad||phase_==P::ManualFactory||phase_==P::Returning||phase_==P::Selecting){
            if(phase_==P::Pad&&(r.owner!=Owner::Low||r.no_writer))return fail();
            if(phase_==P::ManualFactory&&!factory)return fail();
            manual_.observe_pad(now,true,f.pad.keys,f.pad.axes);
            Status facts=r;
            facts.centered=r.centered&&f.level;
            auto q=manual_.step(now,facts,f.link_ok,f.health);
            if(q==Request::Fault)return fail();
            if(q==Request::StopLow){phase_=P::Returning;return Intent::StopLow;}
            if(q==Request::SelectAI){phase_=P::Selecting;return Intent::SelectAI;}
            if(q==Request::ReleaseAI){
                // Manual AI -> Low already satisfies the original prone-only gate.
                phase_=P::Releasing;releasing_keys_=768;manual_=OwnershipSupervisor{};
                since_=-1;deadline_=now+6000;return Intent::ReleaseAI;
            }
            if(phase_==P::Selecting&&factory&&r.ai_damping&&prone)
                phase_=P::ManualFactory;
            return Intent::None;
        }
        // The two physical keys are seldom released on the same input report.
        // Only permit a shrinking subset of the original chord, never a new press.
        if(releasing_keys_){
            if(f.pad.keys & ~releasing_keys_)return fail();
            releasing_keys_=f.pad.keys;
            auto released=f.pad;released.keys=0;quiet=r.centered&&neutral(released);
        }
        if(!quiet||now>deadline_)return fail();
        if(phase_==P::Descending||phase_==P::Settling){
            if(!factory)return fail();
            if(phase_==P::Descending){
                down_ack_|=f.ack_down;
                if(!down_ack_)return Intent::None;
                phase_=P::Settling;
            }
            if(!dwell(now,prone&&r.ai_damping,1000))return Intent::None;
            since_=-1;phase_=P::Releasing;deadline_=now+6000;
            return Intent::ReleaseAI;
        }
        if(!prone)return fail();
        if(phase_==P::Releasing){
            if(!factory && !(r.owner==Owner::None && r.no_writer))return fail();
            if(!dwell(now,!releasing_keys_&&r.owner==Owner::None&&r.no_writer&&r.modes_zero,2000))return Intent::None;
            phase_=P::Starting;deadline_=now+5000;
            return Intent::StartPassive;
        }
        if(phase_==P::Starting){
            if(r.owner==Owner::None&&r.no_writer&&r.modes_zero)return Intent::None;
            if(r.owner!=Owner::Low||!r.low_passive||r.no_writer)return fail();
            phase_=P::Pad;
            return Intent::None;
        }
        return fail();
    }
};
}
