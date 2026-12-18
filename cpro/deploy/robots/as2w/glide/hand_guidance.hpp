#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace as2w::glide_v49 {

using Vec3 = std::array<double, 3>;
using Quat = std::array<double, 4>;  // WXYZ

inline Vec3 add(Vec3 a, Vec3 b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
inline Vec3 sub(Vec3 a, Vec3 b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
inline Vec3 scale(Vec3 a, double k) { return {a[0] * k, a[1] * k, a[2] * k}; }
inline double dot(Vec3 a, Vec3 b) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
inline Vec3 cross(Vec3 a, Vec3 b) {
    return {a[1]*b[2] - a[2]*b[1], a[2]*b[0] - a[0]*b[2], a[0]*b[1] - a[1]*b[0]};
}
inline Vec3 rotate(Quat q, Vec3 v) {
    const Vec3 u{q[1], q[2], q[3]};
    const auto uv = cross(u, v);
    return add(v, scale(add(scale(uv, q[0]), cross(u, uv)), 2.0));
}
inline Quat conjugate(Quat q) { return {q[0], -q[1], -q[2], -q[3]}; }
inline Quat axis_rotation(std::size_t axis, double angle) {
    Quat q{std::cos(angle / 2), 0, 0, 0};
    q[axis + 1] = std::sin(angle / 2);
    return q;
}
template<class Scalar, std::size_t N>
inline bool finite(const std::array<Scalar, N>& values) {
    return std::all_of(values.begin(), values.end(), [](Scalar v) { return std::isfinite(v); });
}
inline bool age_ok(double age, double max_age) { return age >= 0 && age <= max_age; }
inline constexpr double radians(double degrees) { return degrees * 0.017453292519943295; }

enum class Side { Right, Left };
enum class Mode { Disabled, Shadow, Enabled };
enum class CommandProfile { Deployment, Simulation };
enum class State { Legacy, AwaitRelease, Ready, Settling, Neutral, Holding, Guiding, Returning };
enum class Stop { None, Released, Operator, Feedback, Balance, Excursion };

struct Command { float vx{}, vy{}, wz{}; };  // m/s, m/s, rad/s
struct MotorTarget { float q{}, dq{}, kp{}, kd{}, tau{}; };
struct Feedback {
    std::array<double, 16> q{}, dq{};  // canonical policy order, radians and rad/s
    Quat world_from_body{};
    Vec3 gyro_body_rad_s{};
    double age_s{-1};  // age of the current, guard-accepted LowState
};
struct Input {
    Feedback feedback;
    double dt_s{}, glide_age_s{}, remote_age_s{-1};
    bool glide{}, existing_guards_ok{}, sticks_neutral{}, held{};
};
struct Decision {
    State state{State::Legacy};
    Stop stop{Stop::None};
    Command geometric{}, solved{}, request{};
    bool owns_intent{}, start{}, suppress_heading{}, has_solution{}, hold_arm{}, hold_gains{};
    double arm_mix{}, forward_m{}, roll_rad{}, task_tilt_rad{}, measured_wz_rad_s{}, rear_wheel_peak_rad_s{};
    Vec3 arm_center{}, arm_origin{};
};
struct PolicySample {
    Decision hand;
    Command into_onnx;
    bool hand_applied{};
};

struct CommandLimits { float vx, wz; };
inline constexpr CommandLimits deployment_limits{.2f, .2f};
inline constexpr CommandLimits simulation_limits{
    std::numeric_limits<float>::infinity(), std::numeric_limits<float>::infinity()};
inline constexpr Quat body_from_task{0.7058267388612773, 4.936907467804278e-05, 0.7083845070661923, 4.919081746296822e-05};
inline constexpr Vec3 lower_rad{-0.785, -2.0, -2.7677};
inline constexpr Vec3 upper_rad{0.785, 3.492, -0.8133};
// Thigh pitch can move through its mechanical range. Roll and the locked calf
// keep their capture-relative limits.
inline constexpr double free_pitch = std::numeric_limits<double>::infinity();
inline constexpr Vec3 soft_excursion{radians(8), free_pitch, radians(4)};
inline constexpr Vec3 max_excursion{radians(17), free_pitch, radians(8)};
inline constexpr Vec3 guide_kp{4., 2., 35.}, guide_kd{.2, .2, 1.2};
inline constexpr Vec3 hold_kp{5., 6., 35.};
inline constexpr double t1_gravity_scale = .60;
inline constexpr double t1_pd_limit_nm = 1.;
inline constexpr double t1_rest_rate_rad_s = .50;
inline constexpr double arm_torque_cap_nm = 6.;
inline constexpr double yaw_kp = 20., yaw_kd = .4;
inline constexpr double yaw_enter_rad = radians(6), yaw_exit_rad = radians(4);
inline constexpr double pitch_roll_allowance = .80;
inline constexpr double max_feedback_age_s = 0.025;
inline constexpr double max_remote_age_s = 0.10;
inline constexpr double max_decision_age_s = 0.050;
inline constexpr double transition_s = 0.40;

inline Vec3 arm_slice(const std::array<double, 16>& values, Side side) {
    const std::size_t base = side == Side::Right ? 0 : 3;
    return {values[base], values[base + 1], values[base + 2]};
}
inline bool inside(const Vec3& q, double margin) {
    for (std::size_t i = 0; i < q.size(); ++i) {
        if (!(q[i] >= lower_rad[i] + margin && q[i] <= upper_rad[i] - margin)) return false;
    }
    return true;
}
inline bool within_excursion(Vec3 q, Vec3 origin) {
    const auto delta = sub(q, origin);
    for (std::size_t i = 0; i < q.size(); ++i) {
        if (std::abs(delta[i]) > max_excursion[i]) return false;
    }
    return true;
}
inline double peak(Vec3 a) { return std::max({std::abs(a[0]), std::abs(a[1]), std::abs(a[2])}); }

struct Motion {
    bool valid{};
    Vec3 up_body{};
    double tilt_rad{}, yaw_rate_rad_s{}, rear_peak_rad_s{};
};

inline Motion motion(const Feedback& f) {
    if (!age_ok(f.age_s, max_feedback_age_s) || !finite(f.q) || !finite(f.dq) ||
        !finite(f.world_from_body) || !finite(f.gyro_body_rad_s)) return {};
    Quat attitude = f.world_from_body;
    const double norm = std::hypot(std::hypot(attitude[0], attitude[1]), std::hypot(attitude[2], attitude[3]));
    if (!(norm >= 0.95 && norm <= 1.05)) return {};
    for (auto& v : attitude) v /= norm;
    const Vec3 up_body = rotate(conjugate(attitude), {0, 0, 1});
    const Vec3 up_task = rotate(conjugate(body_from_task), up_body);
    const Vec3 gyro = rotate(conjugate(body_from_task), f.gyro_body_rad_s);
    const double yaw_rate = (gyro[1]*up_task[1] + gyro[2]*up_task[2]) /
                            std::max(1e-4, 1 - up_task[0]*up_task[0]);
    return {true, up_body, std::acos(std::clamp(up_task[2], -1.0, 1.0)), yaw_rate,
            std::max(std::abs(f.dq[14]), std::abs(f.dq[15]))};
}

inline bool balance_ok(const Motion& m, Vec3 dq) {
    return m.tilt_rad <= radians(9) && std::abs(m.yaw_rate_rad_s) <= 0.38 && peak(dq) <= 1.5;
}

struct ArmModel { double forward_m{}; Vec3 gravity_nm{}; };

// Joint origins, masses and COMs from the frozen source URDF (FR or FL).
// wheel-centre lateral offset for FK from glide26000 config/contract.json.
inline ArmModel arm_model(Side side, const Vec3& q, Vec3 up_body) {
    const double s = side == Side::Left ? 1.0 : -1.0;
    const auto roll = axis_rotation(0, q[0]);
    const auto thigh = axis_rotation(1, q[1]);
    const auto calf = axis_rotation(1, q[1] + q[2]);
    const auto leg = [roll](Quat pitch, Vec3 v) { return rotate(roll, rotate(pitch, v)); };
    const Vec3 o0{0.2119, s * 0.060, 0};
    const Vec3 o1 = add(o0, rotate(roll, {0, s * 0.1054, 0}));
    const Vec3 o2 = add(o1, leg(thigh, {0, 0, -0.212}));
    const Vec3 o3 = add(o2, leg(calf, {0, 0, -0.212}));
    const Vec3 hand = add(o3, leg(calf, {0, s * 0.05461428966373205, 0}));
    const std::array<Vec3, 4> com{
        add(o0, rotate(roll, {-0.0046547, -s * 0.0088505, s > 0 ? 3.4235e-5 : 3.4234e-5})),
        add(o1, leg(thigh, {-0.0060187, -s * 0.02408, -0.037399})),
        add(o2, leg(calf, {s > 0 ? 0.0015109 : 0.0015111, s * 0.0022187, -0.16915})),
        add(o3, leg(calf, {0, s * 0.053412, 0}))};
    const std::array<Vec3, 3> origin{o0, o1, o2};
    const Vec3 pitch_axis = rotate(roll, {0, 1, 0});
    const std::array<Vec3, 3> axis{Vec3{1, 0, 0}, pitch_axis, pitch_axis};
    const std::array<double, 4> mass{0.75, 1.41, 1.10, 0.595};
    ArmModel result{dot(rotate(body_from_task, {1, 0, 0}), hand), {}};
    for (std::size_t i = 0; i < origin.size(); ++i) {
        for (std::size_t j = i; j < com.size(); ++j) {
            result.gravity_nm[i] += mass[j] * 9.80665 * dot(up_body, cross(axis[i], sub(com[j], origin[i])));
        }
    }
    return result;
}

inline double slew(double value, double target, double rate, double dt) {
    return value + std::clamp(target - value, -rate * dt, rate * dt);
}

inline MotorTarget blend_motor(const MotorTarget& previous, const MotorTarget& next, double mix) {
    const double old_kp = (1-mix)*previous.kp, new_kp = mix*next.kp;
    const double old_kd = (1-mix)*previous.kd, new_kd = mix*next.kd;
    const double kp = old_kp + new_kp, kd = old_kd + new_kd;
    return {
        static_cast<float>(kp > 0 ? (old_kp*previous.q + new_kp*next.q)/kp : next.q),
        static_cast<float>(kd > 0 ? (old_kd*previous.dq + new_kd*next.dq)/kd : next.dq),
        static_cast<float>(kp), static_cast<float>(kd),
        static_cast<float>((1-mix)*previous.tau + mix*next.tau),
    };
}

class Guidance {
public:
    explicit Guidance(Side side, Mode mode = Mode::Disabled, CommandProfile profile = CommandProfile::Deployment)
        : side_(side), mode_(mode),
          limits_(profile == CommandProfile::Simulation ? simulation_limits : deployment_limits) {}

    Decision step(const Input& input) {
        if (mode_ == Mode::Disabled || !input.glide || !input.existing_guards_ok) {
            reset();
            return {};
        }
        const Motion m = motion(input.feedback);
        const auto q = arm_slice(input.feedback.q, side_);
        const auto dq = arm_slice(input.feedback.dq, side_);
        const double dt = input.dt_s;
        const bool valid_dt = dt > 0 && dt <= 0.05;
        const bool fresh = m.valid && age_ok(input.remote_age_s, max_remote_age_s) &&
                           std::isfinite(input.glide_age_s) && valid_dt;
        Decision out;
        out.task_tilt_rad = m.tilt_rad;
        out.measured_wz_rad_s = m.yaw_rate_rad_s;
        out.rear_wheel_peak_rad_s = m.rear_peak_rad_s;
        if (!fresh) {
            stop(Stop::Feedback, false);
            if (!m.valid || !valid_dt) mix_ = 0;
            return returning(out, valid_dt ? dt : 0, true);
        }
        if (!input.held) {
            if (gripped_) stop(Stop::Released, true);
            release_seen_ = true;
            if (return_pending_) return returning(out, dt, !balance_ok(m, dq));
            const bool quiet = input.sticks_neutral && input.glide_age_s >= 2.0 &&
                               m.tilt_rad <= radians(5) && std::abs(m.yaw_rate_rad_s) <= 0.12 &&
                               peak(dq) <= 0.15 && inside(q, 0.08);
            quiet_age_ = quiet ? quiet_age_ + dt : 0;
            out.state = quiet_age_ >= 0.60 ? State::Ready : State::AwaitRelease;
            return out;
        }
        if (return_pending_) return returning(out, dt, stop_ != Stop::Released && stop_ != Stop::Operator);
        if (!input.sticks_neutral || !balance_ok(m, dq) || !inside(q, 0.04)) {
            const Stop why = !input.sticks_neutral ? Stop::Operator : Stop::Balance;
            stop(why, false);
            return returning(out, dt, why != Stop::Operator);
        }
        if (!gripped_) {
            if (!release_seen_ || quiet_age_ < 0.60 ||
                m.tilt_rad > radians(5) || std::abs(m.yaw_rate_rad_s) > 0.12 ||
                peak(dq) > 0.15 || !inside(q, 0.08)) {
                release_seen_ = false;
                quiet_age_ = 0;
                out.state = State::AwaitRelease;
                return out;
            }
            gripped_ = true;
            out.start = true;
            origin_ = center_ = q;
        }
        if (!within_excursion(q, origin_)) {
            stop(Stop::Excursion, false);
            return returning(out, dt, true);
        }
        mix_ = std::min(1.0, mix_ + dt / transition_s);
        out.owns_intent = true;
        out.arm_mix = mix_;
        out.arm_origin = origin_;
        out.arm_center = center_;
        const auto model = arm_model(side_, q, m.up_body);
        if (settle_age_ < 0.60) {
            settle_age_ += dt;
            out.state = State::Settling;
            if (settle_age_ >= 0.60) {
                gesture_origin_ = q;
                hand_origin_m_ = model.forward_m;
            }
            return out;
        }
        const auto delta = sub(q, gesture_origin_);
        const double x = model.forward_m - hand_origin_m_;
        const double pitch = -delta[1];
        const double roll = delta[0];
        out.has_solution = true;
        out.forward_m = x;
        out.roll_rad = roll;
        out.geometric = {static_cast<float>(2*x), 0, static_cast<float>(yaw_kp*roll + yaw_kd*dq[0])};
        // Longitudinal hand loads also move the AS2W hip because the wheel is offset.
        // Widen the roll deadzone with pitch excursion without manufacturing a signed roll.
        const double roll_allowance = pitch_roll_allowance*std::abs(delta[1]);
        const double steer = std::max(std::abs(roll) - roll_allowance, 0.);
        turn_ = steer > (turn_ ? yaw_exit_rad : yaw_enter_rad);
        // A twist moves the wheel forward as it rotates about the offset hip. Rearm
        // translation only after pitch or the hand displacement comes back to neutral.
        if (turn_) translation_blocked_ = true;
        else if (std::abs(pitch) <= radians(1.5) || std::abs(x) <= 0.009) translation_blocked_ = false;
        forward_ = !translation_blocked_ && pitch*x > 0 &&
                   std::abs(pitch) > radians(forward_ ? 1.5 : 3.0) &&
                   std::abs(x) > (forward_ ? 0.009 : 0.016);
        const double vx = forward_ ? std::copysign(2*(std::abs(x) - 0.009), x) : 0;
        const double yaw_eff = std::copysign(std::max(steer - yaw_exit_rad, 0.), roll);
        const double yaw_pd = yaw_kp*yaw_eff + yaw_kd*dq[0];
        const double wz = turn_ && yaw_pd*roll > 0 ? yaw_pd : 0;
        out.solved = {static_cast<float>(vx), 0, static_cast<float>(wz)};
        vx_ = forward_ ? slew(vx_, std::clamp(vx, -double(limits_.vx), double(limits_.vx)), 0.22, dt) : 0;
        wz_ = turn_ ? slew(wz_, std::clamp(wz, -double(limits_.wz), double(limits_.wz)), 0.40, dt) : 0;
        if (forward_ || turn_) {
            arm_quiet_age_ = 0;
            arm_hold_ = false;
            for (std::size_t i = 0; i < 2; ++i) {
                center_[i] = slew(center_[i], origin_[i], t1_rest_rate_rad_s, dt);
            }
            out.state = State::Guiding;
        } else {
            if (!arm_hold_) {
                arm_quiet_age_ = peak(dq) <= 0.10 ? arm_quiet_age_ + dt : 0;
                if (arm_quiet_age_ >= 0.30) {
                    center_[0] = q[0];
                    center_[1] = q[1];
                    arm_hold_ = true;
                }
            }
            out.state = arm_hold_ ? State::Holding : State::Neutral;
        }
        out.hold_arm = out.hold_gains = arm_hold_;
        out.arm_center = center_;
        out.request = {static_cast<float>(vx_), 0, static_cast<float>(wz_)};
        return out;
    }

    template<class LegacyConditioner>
    PolicySample condition(const Decision& decision, Command joystick, LegacyConditioner condition_legacy) const {
        const bool apply = mode_ == Mode::Enabled && decision.owns_intent;
        // Call exactly once. A start edge lets the existing heading hold capture the current yaw.
        auto command = condition_legacy(apply ? decision.request : joystick, apply && decision.start);
        if (apply) {
            command = finite(std::array<float, 3>{command.vx, command.vy, command.wz}) ? command : Command{};
            command.vx = decision.request.vx == 0 ? 0 : std::clamp(command.vx, -limits_.vx, limits_.vx);
            command.vy = 0;
            command.wz = decision.suppress_heading ? 0 : std::clamp(command.wz, -limits_.wz, limits_.wz);
        }
        return {decision, command, apply};
    }

    // Apply after policy target creation, before existing limits, safety gates and DDS mapping.
    // The writer provides a coherent 50 Hz decision snapshot and its age, plus its freshest feedback.
    bool overlay_arm(const Decision& decision, double decision_age_s, const Feedback& feedback,
                     std::array<MotorTarget, 16>& targets) const {
        if (mode_ != Mode::Enabled || decision.arm_mix <= 0 ||
            !age_ok(decision_age_s, max_decision_age_s)) return false;
        const Motion m = motion(feedback);
        const Vec3 q = arm_slice(feedback.q, side_), dq = arm_slice(feedback.dq, side_);
        if (!m.valid || !inside(q, 0.04) || !balance_ok(m, dq) ||
            !within_excursion(q, decision.arm_origin)) return false;
        const auto model = arm_model(side_, q, m.up_body);
        const double mix = decision.arm_mix;
        const std::size_t slot = side_ == Side::Right ? 0 : 3;
        const auto gravity_at_entry = arm_model(side_, decision.arm_origin, m.up_body).gravity_nm;
        for (std::size_t i = 0; i < q.size(); ++i) {
            const bool calf = i == 2;
            const double low = std::max(lower_rad[i] + 0.08, decision.arm_origin[i] - soft_excursion[i]);
            const double high = std::min(upper_rad[i] - 0.08, decision.arm_origin[i] + soft_excursion[i]);
            const double outside = q[i] - std::clamp(q[i], low, high);
            const double limit_torque = outside == 0 ? 0 : -24*outside - 1.2*dq[i];
            MotorTarget next{
                static_cast<float>(std::clamp(decision.arm_center[i], low, high)), 0,
                static_cast<float>(decision.hold_gains ? hold_kp[i] : guide_kp[i]),
                static_cast<float>(guide_kd[i]), 0,
            };
            const double pd = next.kp*(next.q - q[i]) - next.kd*dq[i];
            // Keep full gravity support at the captured pose. The T1 scaling applies
            // to the change in gravity torque as AS2W's proximal joints move.
            const double gravity = calf || decision.hold_gains ? model.gravity_nm[i] :
                gravity_at_entry[i] + t1_gravity_scale*(model.gravity_nm[i] - gravity_at_entry[i]);
            const double tracking = calf ? pd : std::clamp(pd, -t1_pd_limit_nm, t1_pd_limit_nm);
            const double torque = std::clamp(gravity + tracking + limit_torque,
                                             -arm_torque_cap_nm, arm_torque_cap_nm);
            // Encode the capped torque with native PD gains using the fresh encoder sample.
            next.tau = static_cast<float>(torque - pd);
            auto& target = targets[slot + i];
            target = blend_motor(target, next, mix);
        }
        return true;
    }

private:
    void reset() {
        gripped_ = arm_hold_ = forward_ = turn_ = release_seen_ = return_pending_ = hold_on_return_ = false;
        translation_blocked_ = false;
        quiet_age_ = settle_age_ = arm_quiet_age_ = mix_ = vx_ = wz_ = 0;
        stop_ = Stop::None;
    }
    void stop(Stop why, bool released) {
        if (gripped_) {
            return_pending_ = true;
            hold_on_return_ = arm_hold_;
            stop_ = why;
        }
        if (return_pending_ && why == Stop::Feedback) stop_ = why;
        gripped_ = arm_hold_ = forward_ = turn_ = translation_blocked_ = false;
        release_seen_ = released;
        quiet_age_ = settle_age_ = arm_quiet_age_ = vx_ = wz_ = 0;
    }
    Decision returning(Decision out, double dt, bool suppress_heading) {
        out.state = State::AwaitRelease;
        if (!return_pending_) return out;
        mix_ = std::max(0.0, mix_ - dt / transition_s);
        out.state = State::Returning;
        out.stop = stop_;
        out.owns_intent = true;
        out.suppress_heading = suppress_heading;
        out.hold_gains = hold_on_return_;
        out.arm_mix = mix_;
        out.arm_center = center_;
        out.arm_origin = origin_;
        if (mix_ <= 0) return_pending_ = false;
        return out;
    }
    const Side side_;
    const Mode mode_;
    const CommandLimits limits_;
    bool release_seen_{}, gripped_{}, return_pending_{}, hold_on_return_{}, forward_{}, turn_{}, arm_hold_{};
    bool translation_blocked_{};
    Stop stop_{Stop::None};
    double quiet_age_{}, settle_age_{}, arm_quiet_age_{}, mix_{}, vx_{}, wz_{}, hand_origin_m_{};
    Vec3 origin_{}, gesture_origin_{}, center_{};
};

}  // namespace as2w::glide_v49
