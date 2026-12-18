#pragma once
#include "cadence.hpp"

namespace cpro {

// Data-freshness view used by the ownership supervisor. It wraps the existing
// tick-progress Stream and adds the age of the snapshot actually read by the
// consumer (microseconds), which a tick counter alone cannot see.
//
// Grades:
//   Waiting   no committed tick yet; not healthy.
//   Ok        committed tick advancing, age < 10 ms, tick hold < 10 ms.
//   Degraded  age or tick hold >= 10 ms. Blocks a new handover but has not
//             latched a loss.
//   Lost      no tick progress / time or tick backwards / age >= 50 ms.
//             Latched for this object's lifetime; a new supervisor session is
//             required. There is deliberately no clear().
//
// Link selection/loss lives in LinkGate + OwnershipSupervisor::step(link_ok),
// not here: before LinkGate becomes Ready, link_ok is legitimately false and
// must not prematurely latch this data object. Remove this object / create a
// new session when a new link session is deliberately started.
//
// These are prototype thresholds, not a motor watchdog. `age_us` must be
// measured from the timestamp of the snapshot being consumed, not from the
// callback's latest receive time. Synthetic tests only; no claim about the
// unmeasured network transit time.
class DataHealth {
public:
    enum class Grade { Waiting, Ok, Degraded, Lost };

    struct Report {
        Grade grade = Grade::Waiting;
        bool ok() const { return grade == Grade::Ok; }
    };

    Report observe(int64_t now_us, uint32_t tick, bool committed, int64_t age_us) {
        if (lost_) return {Grade::Lost};
        const auto health = stream_.observe(now_us, tick, committed);
        if (health == Stream::Lost || age_us < 0 || age_us >= 50000) {
            lost_ = true;
            return {Grade::Lost};
        }
        if (health == Stream::Waiting) return {Grade::Waiting};
        if (health == Stream::Degraded || age_us >= 10000) {
            return {Grade::Degraded};
        }
        return {Grade::Ok};
    }

    bool lost() const { return lost_; }

private:
    Stream stream_;
    bool lost_ = false;
};

}  // namespace cpro
