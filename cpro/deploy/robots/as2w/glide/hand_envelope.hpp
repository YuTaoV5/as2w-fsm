#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>

namespace as2w_v49_glide {

inline constexpr float HandVxLimit = .50f, HandWzLimit = .50f;
inline constexpr double HandRollCalfRateLimit = 1.50;
inline constexpr double HandPitchSoftRate = 1.50, HandPitchHardRate = 2.20;

enum class HandProtection {
    None, YawSoft, PitchSoft, YawAndPitchSoft, YawHard, YawDwell,
    PitchHard, BodyTilt, JointRange, RollCalfRate, FeedbackInvalid
};

struct HandMotionSample {
    double pitch_delta{}, pitch_rate{}, dt{};
    HandProtection arm_guard = HandProtection::None;
};

struct HandEnvelopeResult {
    std::array<float, 3> nominal{}, command{};
    double yaw_rate{}, yaw_soft{}, yaw_hard{}, yaw_excess_s{};
    double yaw_scale = 1., pitch_scale = 1.;
    HandProtection reason = HandProtection::None;
    bool vx_capped = false, wz_capped = false, stopped = false;
};

class HandEnvelope {
public:
    void reset() {
        yaw_history_.clear();
        time_ = yaw_excess_s_ = 0.;
        excess_direction_ = 0;
    }

    HandEnvelopeResult apply(const std::array<float, 3>& nominal, double yaw_rate,
                             const HandMotionSample& motion) {
        HandEnvelopeResult result;
        result.nominal = nominal;
        result.yaw_rate = yaw_rate;
        if (!std::isfinite(yaw_rate) || !std::isfinite(motion.pitch_delta) ||
            !std::isfinite(motion.pitch_rate) || !std::isfinite(motion.dt) ||
            motion.dt <= 0. || motion.dt > .05 ||
            !std::isfinite(nominal[0]) || !std::isfinite(nominal[2]))
            return stop(result, HandProtection::FeedbackInvalid);

        const double bounded_vx = std::clamp(nominal[0], -HandVxLimit, HandVxLimit);
        const double bounded_wz = std::clamp(nominal[2], -HandWzLimit, HandWzLimit);
        result.vx_capped = bounded_vx != nominal[0];
        result.wz_capped = bounded_wz != nominal[2];
        if (motion.arm_guard != HandProtection::None) return stop(result, motion.arm_guard);
        const double pitch_speed = std::abs(motion.pitch_rate);
        if (pitch_speed >= HandPitchHardRate) return stop(result, HandProtection::PitchHard);

        time_ += motion.dt;
        yaw_history_.push_back({time_, bounded_wz});
        while (time_ - yaw_history_.front().time > .12 + 1.e-7) yaw_history_.pop_front();

        const int direction = yaw_rate >= 0. ? 1 : -1;
        double yaw_reference = 0.;
        for (const auto& entry : yaw_history_) yaw_reference = std::max(yaw_reference, direction * entry.wz);
        result.yaw_soft = std::max(.38, yaw_reference + .08);
        result.yaw_hard = std::max(.45, yaw_reference + .15);
        const double rate = std::abs(yaw_rate);
        if (rate >= result.yaw_hard) return stop(result, HandProtection::YawHard);

        if (rate > result.yaw_soft) {
            yaw_excess_s_ = excess_direction_ == direction ? yaw_excess_s_ + motion.dt : 0.;
            excess_direction_ = direction;
            result.yaw_excess_s = yaw_excess_s_;
            if (yaw_excess_s_ + 1.e-7 >= .10) return stop(result, HandProtection::YawDwell);
            result.yaw_scale = (result.yaw_hard - rate) / (result.yaw_hard - result.yaw_soft);
            result.reason = HandProtection::YawSoft;
        } else {
            yaw_excess_s_ = 0.;
            excess_direction_ = 0;
        }

        const bool opening = motion.pitch_delta * motion.pitch_rate > 0.;
        if (opening && pitch_speed > HandPitchSoftRate && nominal[0] != 0.f) {
            result.pitch_scale = (HandPitchHardRate - pitch_speed) / (HandPitchHardRate - HandPitchSoftRate);
            result.reason = result.reason == HandProtection::YawSoft ? HandProtection::YawAndPitchSoft
                                                                     : HandProtection::PitchSoft;
        }
        result.command = {
            static_cast<float>(bounded_vx * std::min(result.yaw_scale, result.pitch_scale)),
            0.f, static_cast<float>(bounded_wz * result.yaw_scale)};
        return result;
    }

private:
    static HandEnvelopeResult stop(HandEnvelopeResult result, HandProtection reason) {
        result.reason = reason;
        result.stopped = true;
        return result;
    }

    struct YawSample { double time, wz; };
    std::deque<YawSample> yaw_history_;
    double time_{}, yaw_excess_s_{};
    int excess_direction_{};
};
}  // namespace as2w_v49_glide
