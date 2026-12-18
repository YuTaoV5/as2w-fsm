#pragma once

#include "glide_controller.hpp"
#include "hand_guidance.hpp"

namespace as2w_v49_glide {
namespace auto_hand {
namespace hand = as2w::glide_v49;

enum class Mode { Legacy, Shadow, Active };
enum class Phase { Preparing, Neutral, Longitudinal, Turning, Decelerating, Guard, WaitingNeutral };

inline constexpr hand::Vec3 kp{4., 2., 25.}, kd{.2, .2, .8};
inline constexpr std::array<hand::Side, 2> sides{hand::Side::Right, hand::Side::Left};
inline constexpr double enter_pitch = hand::radians(5.), exit_pitch = hand::radians(3.);
inline constexpr double enter_roll = hand::radians(6.), exit_roll = hand::radians(4.);
inline constexpr double enter_x = .020, exit_x = .009;
inline constexpr double rearm_zero_seconds = 1.;

inline hand::Vec3 reference(std::size_t side) {
    return {PoseReference[3*side], PoseReference[3*side+1], PoseReference[3*side+2]};
}

inline hand::Feedback feedback(const SensorState& sensor, double age) {
    hand::Feedback f;
    for (std::size_t i = 0; i < MotorCount; ++i) {
        f.q[i] = sensor.position[Pol2Cfg[i]];
        f.dq[i] = sensor.velocity[Pol2Cfg[i]];
    }
    std::copy(sensor.body_to_world_wxyz.begin(), sensor.body_to_world_wxyz.end(), f.world_from_body.begin());
    std::copy(sensor.gyro.begin(), sensor.gyro.end(), f.gyro_body_rad_s.begin());
    f.age_s = age;
    return f;
}

struct Gesture {
    double x{}, pitch{}, roll{}, vx{}, wz{};
    int forward_ticks{}, turn_ticks{}, forward_sign{}, steer_sign{};
    HandProtection arm_guard = HandProtection::None;

    void update(const hand::Feedback& f, const hand::Motion& m, std::size_t i,
                bool allowed, bool following, bool steering) {
        const auto q = hand::arm_slice(f.q, sides[i]);
        const auto dq = hand::arm_slice(f.dq, sides[i]);
        const auto neutral = reference(i);
        x = hand::arm_model(sides[i], q, m.up_body).forward_m
            - hand::arm_model(sides[i], neutral, m.up_body).forward_m;
        pitch = neutral[1]-q[1];
        roll = q[0]-neutral[0];
        vx = wz = 0.;
        const bool joints_ok = hand::inside(q, .04) && hand::within_excursion(q, neutral);
        const bool roll_calf_ok = std::max(std::abs(dq[0]), std::abs(dq[2])) <= HandRollCalfRateLimit;
        arm_guard = !joints_ok ? HandProtection::JointRange : !roll_calf_ok ? HandProtection::RollCalfRate
                                                                           : HandProtection::None;
        allowed = allowed && arm_guard == HandProtection::None;
        const double steer = std::max(std::abs(roll)-.8*std::abs(pitch), 0.);
        const int x_sign = x >= 0. ? 1 : -1;
        const int roll_sign = roll >= 0. ? 1 : -1;
        following = following && forward_sign == x_sign;
        steering = steering && steer_sign == roll_sign;
        const bool forward = allowed && pitch*x > 0. && std::abs(pitch) >= (following ? exit_pitch : enter_pitch)
                             && std::abs(x) >= (following ? exit_x : enter_x);
        const bool turn = allowed && steer >= (steering ? exit_roll : enter_roll);
        forward_ticks = forward ? (forward_sign == x_sign ? std::min(forward_ticks+1, 10) : 1) : 0;
        turn_ticks = turn ? (steer_sign == roll_sign ? std::min(turn_ticks+1, 6) : 1) : 0;
        forward_sign = forward ? x_sign : 0;
        steer_sign = turn ? roll_sign : 0;
        if (forward && (following || forward_ticks >= 10))
            vx = std::copysign(2.*(std::abs(x)-exit_x), x);
        if (turn && (steering || turn_ticks >= 6)) {
            const double effort = std::copysign(4.*(steer-exit_roll), roll)+.20*dq[0];
            wz = effort*roll > 0. ? effort : 0.;
        }
    }
};

struct Decision {
    Phase phase{Phase::Preparing};
    int side = -1;
    int request_side = -1;
    hand::Command solved{}, request{};
    std::array<Gesture, 2> gesture{};
    double mix{}, tilt{};
    bool capture_heading{};
    HandProtection protection = HandProtection::None;
};

inline double shape(double value, double solved, double rise, double fall, double cap, double dt) {
    const double goal = std::clamp(solved, -cap, cap);
    const bool crossing = value*goal < 0.;
    const bool reducing = crossing || std::abs(goal) < std::abs(value);
    return hand::slew(value, crossing ? 0. : goal, reducing ? fall : rise, dt);
}

class Guidance {
public:
    explicit Guidance(Mode mode) : mode_(mode) {}

    void reset() {
        gesture_ = {};
        vx_ = wz_ = mix_ = 0.;
        side_ = request_side_ = -1;
        driving_ = steering_ = recovering_ = false;
        zero_command_age_ = 0.;
        was_waiting_at_zero_ = false;
    }

    void set_mode(Mode mode) {
        if (mode == mode_) return;
        const double mix = mix_;
        reset();  // Do not promote a previous shadow request into an active command.
        mode_ = mode;
        mix_ = mix;  // The physical arm controller does not switch with command authority.
    }

    void stop_hand_at_zero() {
        vx_ = wz_ = 0.;
        side_ = request_side_ = -1;
        driving_ = steering_ = false;
        recovering_ = was_waiting_at_zero_ = true;
        zero_command_age_ = 0.;
    }

    Decision step(const hand::Feedback& f, double age, double dt, bool manual, bool yaw_braking) {
        const auto m = hand::motion(f);
        const bool valid = m.valid && m.tilt_rad <= hand::radians(9.);
        const bool ready = valid && age >= 1.99;
        mix_ = mode_ == Mode::Legacy ? 0. : hand::slew(mix_, valid ? 1. : 0., 1./.40, dt);
        if (manual) recovering_ = true;
        for (std::size_t i = 0; i < gesture_.size(); ++i) {
            const bool chosen = side_ == static_cast<int>(i) && driving_;
            gesture_[i].update(f, m, i, ready && mode_ != Mode::Legacy && !recovering_,
                               chosen && !steering_, chosen && steering_);
        }
        select_side();
        const double raw_wz = side_ < 0 ? 0. : gesture_[side_].wz;
        const double raw_vx = side_ < 0 || raw_wz != 0. ? 0. : gesture_[side_].vx;
        steering_ = raw_wz != 0.;
        const bool was_driving = driving_;
        driving_ = raw_wz != 0. || raw_vx != 0.;
        if (driving_) request_side_ = side_;
        recovering_ = recovering_ || (was_driving && !driving_);
        if (!valid || manual) vx_ = wz_ = 0.;
        vx_ = shape(vx_, raw_vx, .22, .65, HandVxLimit, dt);
        wz_ = shape(wz_, raw_wz, .40, .80, HandWzLimit, dt);
        if (vx_ == 0. && wz_ == 0.) request_side_ = -1;
        // Start timing at the first zero dispatched request, after the slew limiter.
        const bool waiting_at_zero = recovering_ && !manual && vx_ == 0. && wz_ == 0.;
        zero_command_age_ = waiting_at_zero && was_waiting_at_zero_ ? zero_command_age_ + dt : 0.;
        was_waiting_at_zero_ = waiting_at_zero;
        if (waiting_at_zero && zero_command_age_ + 1.e-6 >= rearm_zero_seconds) recovering_ = false;
        const Phase phase = !valid ? Phase::Guard : !ready ? Phase::Preparing :
            raw_wz != 0. ? Phase::Turning : raw_vx != 0. ? Phase::Longitudinal :
            (vx_ != 0. || wz_ != 0.) ? Phase::Decelerating : recovering_ ? Phase::WaitingNeutral : Phase::Neutral;
        const bool capture = mode_ == Mode::Active && driving_ && !was_driving && raw_wz == 0.
                             && wz_ == 0. && !yaw_braking;
        const auto protection = !m.valid ? HandProtection::FeedbackInvalid : !valid ? HandProtection::BodyTilt
                                                                                    : HandProtection::None;
        return {phase, side_, request_side_, {float(raw_vx), 0.f, float(raw_wz)}, {float(vx_), 0.f, float(wz_)},
                gesture_, mix_, m.tilt_rad, capture, protection};
    }

private:
    void select_side() {
        if (gesture_[0].vx*gesture_[1].vx < 0. || gesture_[0].wz*gesture_[1].wz < 0.) {
            side_ = -1;
            return;
        }
        if (side_ >= 0 && (gesture_[side_].vx != 0. || gesture_[side_].wz != 0.)) return;
        side_ = -1;
        for (std::size_t i = 0; side_ < 0 && i < gesture_.size(); ++i)
            if (gesture_[i].wz != 0.) side_ = static_cast<int>(i);
        for (std::size_t i = 0; side_ < 0 && i < gesture_.size(); ++i)
            if (gesture_[i].vx != 0.) side_ = static_cast<int>(i);
    }

    Mode mode_;
    std::array<Gesture, 2> gesture_{};
    double vx_{}, wz_{}, mix_{}, zero_command_age_{};
    int side_ = -1;
    int request_side_ = -1;
    bool driving_{}, steering_{}, recovering_{}, was_waiting_at_zero_{};
};

inline void overlay(const hand::Feedback& f, double mix, Targets& targets) {
    if (mix <= 0.) return;
    const auto m = hand::motion(f);
    if (!m.valid) return;
    for (std::size_t i = 0; i < sides.size(); ++i) {
        const auto q = hand::arm_slice(f.q, sides[i]);
        const auto dq = hand::arm_slice(f.dq, sides[i]);
        const auto neutral = reference(i);
        const auto gravity = hand::arm_model(sides[i], q, m.up_body).gravity_nm;
        const auto gravity0 = hand::arm_model(sides[i], neutral, m.up_body).gravity_nm;
        for (std::size_t j = 0; j < 3; ++j) {
            const double low = std::max(hand::lower_rad[j]+.08, neutral[j]-hand::soft_excursion[j]);
            const double high = std::min(hand::upper_rad[j]-.08, neutral[j]+hand::soft_excursion[j]);
            const double outside = q[j]-std::clamp(q[j], low, high);
            const double limit = outside == 0. ? 0. : -24.*outside-1.2*dq[j];
            const double pd = kp[j]*(neutral[j]-q[j])-kd[j]*dq[j];
            const double ff = j == 2 ? gravity[j] : gravity0[j]+.6*(gravity[j]-gravity0[j]);
            const double tracking = j == 2 ? pd : std::clamp(pd, -1., 1.);
            const double torque = std::clamp(ff+tracking+limit, -6., 6.);
            const auto slot = Pol2Cfg[3*i+j];
            const auto old = targets.motors[slot];
            const auto blended = hand::blend_motor({old.q, old.dq, old.kp, old.kd, old.tau},
                                                  {float(neutral[j]), 0.f, float(kp[j]), float(kd[j]), float(torque-pd)}, mix);
            targets.motors[slot] = {blended.q, blended.dq, blended.kp, blended.kd, blended.tau};
        }
    }
}
}  // namespace auto_hand
}  // namespace as2w_v49_glide
