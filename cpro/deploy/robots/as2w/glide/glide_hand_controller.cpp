#include "glide_hand_controller.hpp"

#include <ostream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace as2w_v49_glide {
namespace {
namespace hand = as2w::glide_v49;

bool fresh_remote(const RemoteSample& remote) {
    return remote.valid && hand::age_ok(remote.age_seconds, hand::max_remote_age_s) &&
           hand::finite(remote.sticks) && hand::finite(remote.joystick);
}

bool manual_input(const RemoteSample& remote) {
    return fresh_remote(remote) &&
           (std::any_of(remote.sticks.begin(), remote.sticks.end(), [](float x) { return std::abs(x) > .05f; }) ||
            std::any_of(remote.joystick.begin(), remote.joystick.end(), [](float x) { return std::abs(x) > ZeroIntentEps; }));
}

const char* name(auto_hand::Mode mode) {
    switch (mode) {
    case auto_hand::Mode::Legacy: return "legacy";
    case auto_hand::Mode::Shadow: return "shadow";
    case auto_hand::Mode::Active: return "active";
    }
    return "unknown";
}

const char* name(Authority authority) {
    switch (authority) {
    case Authority::Inactive: return "inactive";
    case Authority::Parking: return "parking";
    case Authority::Joystick: return "joystick";
    case Authority::Hand: return "hand";
    }
    return "unknown";
}

const char* name(Handoff handoff) {
    switch (handoff) {
    case Handoff::None: return "none";
    case Handoff::Manual: return "manual";
    case Handoff::Released: return "released";
    case Handoff::Interlock: return "interlock";
    case Handoff::FeedbackStale: return "feedback_stale";
    case Handoff::Protected: return "protected";
    }
    return "unknown";
}

const char* name(HandProtection protection) {
    switch (protection) {
    case HandProtection::None: return "none";
    case HandProtection::YawSoft: return "yaw_soft";
    case HandProtection::PitchSoft: return "pitch_soft";
    case HandProtection::YawAndPitchSoft: return "yaw_and_pitch_soft";
    case HandProtection::YawHard: return "yaw_hard";
    case HandProtection::YawDwell: return "yaw_dwell";
    case HandProtection::PitchHard: return "pitch_hard";
    case HandProtection::BodyTilt: return "body_tilt";
    case HandProtection::JointRange: return "joint_range";
    case HandProtection::RollCalfRate: return "roll_calf_rate";
    case HandProtection::FeedbackInvalid: return "feedback_invalid";
    }
    return "unknown";
}
}  // namespace

auto_hand::Mode load_auto_hand_mode(const std::filesystem::path& yaml) {
    const auto field = YAML::LoadFile(yaml.string())["automatic_hand_mode"];
    const auto mode = field ? field.as<std::string>() : std::string{"shadow"};
    if (mode == "legacy") return auto_hand::Mode::Legacy;
    if (mode == "shadow") return auto_hand::Mode::Shadow;
    if (mode == "active") return auto_hand::Mode::Active;
    throw std::invalid_argument("automatic_hand_mode must be legacy, shadow or active");
}

GlideHandController::GlideHandController(Config config, auto_hand::Mode mode)
    : policy_(config), startup_mode_(mode), mode_(mode), hand_(mode), vx_limit_(config.vx_limit), wz_limit_(config.wz_limit) {}

void GlideHandController::arm() {
    policy_.arm();
    mode_ = startup_mode_;
    hand_.set_mode(mode_);
    hand_.reset();
    r2_armed_ = false;
    prior_ = Authority::Inactive;
}

void GlideHandController::stop() {
    policy_.stop();
    mode_ = startup_mode_;
    hand_.set_mode(mode_);
    hand_.reset();
    r2_armed_ = false;
    prior_ = Authority::Inactive;
}

GlideFrame GlideHandController::step(const SensorState& sensor, const RemoteSample& remote,
                                     float feedback_age_s, float dt_s, bool motion_permitted) {
    GlideFrame frame;
    auto& d = frame.dispatch;
    d.hand_mode = mode_;
    if (!motion_permitted || !policy_.armed()) {
        stop();
        d.handoff = Handoff::Interlock;
        d.hand_mode = mode_;
        return frame;
    }
    const auto feedback = auto_hand::feedback(sensor, feedback_age_s);
    if (!hand::motion(feedback).valid || !hand::age_ok(dt_s, .05) || dt_s <= 0.f) {
        stop();
        d.handoff = Handoff::FeedbackStale;
        d.hand.protection = HandProtection::FeedbackInvalid;
        d.hand_mode = mode_;
        return frame;
    }
    const bool manual = manual_input(remote);
    if (!fresh_remote(remote)) {
        r2_armed_ = false;
    } else if (!(remote.buttons & R2ButtonMask)) {
        r2_armed_ = true;
    } else if (r2_armed_) {
        r2_armed_ = false;
        // Consume the rising edge even if the joystick has priority.
        if (!manual && mode_ != auto_hand::Mode::Legacy) {
            mode_ = mode_ == auto_hand::Mode::Shadow ? auto_hand::Mode::Active : auto_hand::Mode::Shadow;
            hand_.set_mode(mode_);
            d.r2_toggled = true;
        }
    }
    d.hand_mode = mode_;
    d.hand = hand_.step(feedback, policy_.frames()*StepDt, dt_s, manual, policy_.braking());
    const bool uses_hand = mode_ == auto_hand::Mode::Active && d.hand.request_side >= 0 &&
        (d.hand.request.vx != 0.f || d.hand.request.wz != 0.f);
    if (manual) {
        d.authority = Authority::Joystick;
        if (prior_ == Authority::Hand) d.handoff = Handoff::Manual;
        d.selected = {std::clamp(remote.joystick[0], -vx_limit_, vx_limit_), 0.f,
                      std::clamp(remote.joystick[2], -wz_limit_, wz_limit_)};
    } else if (uses_hand) {
        d.authority = Authority::Hand;
        d.selected = {d.hand.request.vx, 0.f, d.hand.request.wz};
    } else {
        d.authority = Authority::Parking;
        if (prior_ == Authority::Hand) d.handoff = Handoff::Released;
    }
    const bool capture = (d.authority == Authority::Hand && d.hand.capture_heading) ||
                         (manual && prior_ == Authority::Hand);
    // Apply V2.0 only while the hand owns the command. Parking keeps its original yaw brake.
    const auto path = manual ? IntentPath::Joystick : uses_hand ? IntentPath::Hand : IntentPath::Parking;
    HandMotionSample hand_motion;
    if (uses_hand) {
        const auto side = d.hand.request_side;
        const auto dq = hand::arm_slice(feedback.dq, auto_hand::sides[side]);
        const auto& gesture = d.hand.gesture[side];
        d.arm_pitch_rate = -dq[1];
        hand_motion = {gesture.pitch, d.arm_pitch_rate, dt_s, gesture.arm_guard};
    }
    frame.nominal = policy_.step(sensor, d.selected, feedback_age_s, path, capture, uses_hand ? &hand_motion : nullptr,
                                  fresh_remote(remote) ? dt_s : 0.f);
    if (!frame.nominal.active) {
        stop();
        d.authority = Authority::Inactive;
        d.handoff = Handoff::Interlock;
        d.hand_mode = mode_;
        return frame;
    }
    if (frame.nominal.hand_envelope.stopped) {
        hand_.stop_hand_at_zero();
        d.hand.phase = auto_hand::Phase::Guard;
        d.selected = {};
        d.authority = Authority::Parking;
        d.handoff = Handoff::Protected;
    }
    d.rear_wheel_dq = {float(feedback.dq[14]), float(feedback.dq[15])};
    d.cenet_vx = policy_.last_cenet_output()[0];
    const auto& u = policy_.longitudinal();
    d.parking_phase = static_cast<int>(u.phase);
    d.parking_trigger = static_cast<int>(u.capture.trigger);
    d.parking_distance = u.distance;
    d.parking_vx = u.out;
    d.parking_blend = u.capture.blend;
    prior_ = d.authority;
    frame.motors = motor_targets(frame, sensor, remote, feedback_age_s, 0.f, motion_permitted);
    return frame;
}

Targets GlideHandController::motor_targets(const GlideFrame& frame, const SensorState& sensor,
                                           const RemoteSample&, float feedback_age_s,
                                           float frame_age_s, bool motion_permitted) const {
    if (!frame.nominal.active || !motion_permitted ||
        !hand::age_ok(frame_age_s, hand::max_decision_age_s)) return {};
    const auto f = auto_hand::feedback(sensor, feedback_age_s);
    if (!hand::motion(f).valid) return {};
    auto targets = frame.nominal;
    auto_hand::overlay(f, frame.dispatch.hand.mix, targets);
    // Recompute at every write from nominal, never accumulate corrections.
    const auto& u = policy_.longitudinal();
    if (frame.dispatch.authority == Authority::Parking &&
        u.phase == mode2::AdaptiveParking::Phase::Hold) {
        for (int i : {14,15}) {
            auto& dq = targets.motors[i].dq;
            dq = u.soften(dq, sensor.velocity[i]);
        }
    }
    return targets;
}

void write_glide_hand_csv_header(std::ostream& stream) {
    stream << "mono_ns,lowstate_tick,authority,handoff,hand_phase,side,buttons,arm_mix,"
              "fr_dx_m,fl_dx_m,fr_pitch_rad,fl_pitch_rad,fr_roll_rad,fl_roll_rad,"
              "solved_vx_raw_m_s,solved_wz_raw_rad_s,hand_request_vx_m_s,hand_request_wz_rad_s,"
              "selected_vx,selected_wz,onnx_vx,onnx_vy,onnx_wz,cenet_vx_m_s,"
              "rr_wheel_dq_target,rl_wheel_dq_target,rr_wheel_dq,rl_wheel_dq,hand_mode,r2_toggled,"
              "hand_strategy,request_side,pre_envelope_vx,pre_envelope_wz,body_yaw_rate_rad_s,"
              "arm_pitch_rate_rad_s,yaw_soft_rad_s,yaw_hard_rad_s,yaw_excess_s,yaw_scale,pitch_scale,"
              "vx_capped,wz_capped,protection,parking_phase,parking_trigger,parking_distance_m,parking_vx_m_s,parking_blend\n";
}

void write_glide_hand_csv(std::ostream& s, uint64_t ns, uint32_t tick,
                         const RemoteSample& r, const GlideFrame& frame) {
    const auto& d = frame.dispatch;
    const auto& h = d.hand;
    const auto& g = h.gesture;
    const auto& e = frame.nominal.hand_envelope;
    s << ns << ',' << tick << ',' << name(d.authority) << ',' << name(d.handoff) << ','
      << static_cast<int>(h.phase) << ',' << (h.side == 0 ? "FR" : h.side == 1 ? "FL" : "none") << ','
      << r.buttons << ',' << h.mix << ',' << g[0].x << ',' << g[1].x << ',' << g[0].pitch << ',' << g[1].pitch
      << ',' << g[0].roll << ',' << g[1].roll << ',' << h.solved.vx << ',' << h.solved.wz << ','
      << h.request.vx << ',' << h.request.wz << ',' << d.selected[0] << ',' << d.selected[2] << ','
      << frame.nominal.command[0] << ',' << frame.nominal.command[1] << ',' << frame.nominal.command[2] << ','
      << d.cenet_vx << ',' << frame.motors.motors[15].dq << ',' << frame.motors.motors[14].dq << ','
      << d.rear_wheel_dq[0] << ',' << d.rear_wheel_dq[1] << ',' << name(d.hand_mode) << ',' << int(d.r2_toggled)
      << ",V2.0," << (h.request_side == 0 ? "FR" : h.request_side == 1 ? "FL" : "none")
      << ',' << e.nominal[0] << ',' << e.nominal[2] << ',' << e.yaw_rate << ',' << d.arm_pitch_rate
      << ',' << e.yaw_soft << ',' << e.yaw_hard << ',' << e.yaw_excess_s << ',' << e.yaw_scale << ',' << e.pitch_scale
      << ',' << int(e.vx_capped) << ',' << int(e.wz_capped)
      << ',' << name(e.reason != HandProtection::None ? e.reason : h.protection)
      << ',' << d.parking_phase << ',' << d.parking_trigger << ',' << d.parking_distance
      << ',' << d.parking_vx << ',' << d.parking_blend << '\n';
}
}  // namespace as2w_v49_glide
