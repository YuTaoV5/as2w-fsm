#pragma once
#include <cstdint>
#include <vector>

namespace cpro {

// Pure NIC eligibility facts, filled by a read-only platform adapter.
// A NIC is a candidate for the robot private network only when it exists, has
// carrier and has the robot-subnet IPv4 address. Do NOT add "has a default
// route" or "can reach the Internet" as a criterion: the robot subnet must be
// selected explicitly and traffic must not fall back through wlan0.
//
// Effective LowState progress is checked separately by DataHealth after DDS is
// bound to the selected interface; carrier + address alone prove nothing about
// frames arriving.
struct NicFact {
    bool present = false;
    bool carrier = false;
    bool robot_ipv4 = false;
};

// Chooses exactly one eligible NIC. Before the session becomes Ready, losing
// candidates or becoming ambiguous simply restarts/resets qualification. Once
// Ready, any ambiguity, disappearance, interface-index change or backward time
// latches Fault for this object's lifetime. No silent fallback to another NIC.
class LinkGate {
public:
    enum class State { None, Stabilizing, Ready, Fault };

    State observe(int64_t now_ms, const std::vector<NicFact>& facts,
                  int64_t stable_ms = 1000) {
        if (latched_) return State::Fault;
        if (last_ms_ >= 0 && now_ms <= last_ms_) {
            latched_ = true;
            return State::Fault;
        }
        last_ms_ = now_ms;

        int count = 0;
        int index = -1;
        for (int i = 0; i < static_cast<int>(facts.size()); ++i) {
            const auto& f = facts[i];
            if (f.present && f.carrier && f.robot_ipv4) {
                ++count;
                index = i;
            }
        }

        if (ready_) {
            if (count != 1 || index != chosen_) {
                latched_ = true;
                return State::Fault;
            }
            return State::Ready;
        }
        if (count > 1) {
            // Two possible robot networks is ambiguous: refuse forever in this
            // session instead of guessing or retrying into a flapping state.
            latched_ = true;
            return State::Fault;
        }
        if (count == 0) {
            chosen_ = -1;
            since_ms_ = -1;
            return State::None;
        }
        if (chosen_ != index) {
            chosen_ = index;
            since_ms_ = now_ms;
        }
        if (now_ms - since_ms_ >= stable_ms) {
            ready_ = true;
            return State::Ready;
        }
        return State::Stabilizing;
    }

    int selected() const { return ready_ ? chosen_ : -1; }
    bool latched() const { return latched_; }

private:
    bool ready_ = false;
    bool latched_ = false;
    int chosen_ = -1;
    int64_t since_ms_ = -1;
    int64_t last_ms_ = -1;
};

}  // namespace cpro
