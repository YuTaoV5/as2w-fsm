#pragma once
#include "chord_gate.hpp"
#include "guard.hpp"
#include "health_gate.hpp"

namespace cpro {

// Joins the raw pad gate, link/data health and ownership Guard into one object
// that owns the only long-press timer.
//
// Usage per adapter tick:
//   1. call observe_pad() for every connected/disconnected pad sample;
//   2. call step() at 50 Hz with facts read from the adapter. `facts.chord` is
//      ignored and replaced by the validated chord. facts.healthy/fresh are
//      forced false unless link_ok AND DataHealth is Ok. facts.connected is
//      ANDed with the adapter tick's own connected state so a disconnect during
//      an in-flight transaction cannot be hidden by a stale copy of the flag.
//
// Both calls use the same monotonic millisecond clock. The Guard's existing
// 50 ms step-gap check remains in force. If pad samples stop for > 50 ms, the
// validated chord is dropped and facts.connected is forced false even if
// supervisor steps continue.
//
// The Guard consumes a held chord and counts 2000 ms itself. ChordGate only
// validates the held combination, so there is exactly one long-press timer.
// The returned Request is a request to the privileged adapter, never an RPC
// performed here. A Guard Fault is latched; create a fresh supervisor only as
// a deliberate new session.
class OwnershipSupervisor {
public:
    bool observe_pad(int64_t now_ms, bool connected, uint32_t keys,
                     const int (&axes)[6]) {
        last_pad_ms_ = now_ms;
        connected_ = connected;
        chord_ = pad_.held(now_ms, connected, keys, axes);
        return chord_;
    }

    Request step(int64_t now_ms, Status facts, bool link_ok,
                 const DataHealth::Report& health) {
        const bool pad_fresh =
            last_pad_ms_ >= 0 && now_ms >= last_pad_ms_ && now_ms - last_pad_ms_ <= 50;
        const bool ok = link_ok && health.ok() && pad_fresh;
        facts.chord = ok && chord_;
        facts.connected = facts.connected && connected_ && pad_fresh;
        if (!ok) {
            facts.fresh = false;
            facts.healthy = false;
        }
        last_request_ = guard_.step(now_ms, facts);
        return last_request_;
    }

    bool chord_validated() const { return chord_; }
    Request last_request() const { return last_request_; }

private:
    ChordGate pad_;
    Guard guard_;
    bool chord_ = false;
    bool connected_ = false;
    int64_t last_pad_ms_ = -1;
    Request last_request_ = Request::Wait;
};

}  // namespace cpro
