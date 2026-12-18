#pragma once

// AS2-W Y23 v449-l28-d6-r1 (unified walker, L28 + DOWN6 in-graph) deployment
// controller -- DEPLOYMENT PORT / DRY_RUN_ONLY.
//
// Delivery: AS2W-v449-L28-D6-r1.zip (2026-12-16 17:22)
//   policies/v449.onnx sha256
//     1bda23a21beb179b3a28e1770e628b147499a34728cf5be2cecead9548f9f8de
//   deploy.yaml: observation_size 342, action_size 16, memory_size 4,
//     step_dt 0.02, joint order by-leg, legs kp 55/kd 2, wheels kp 0/kd 1,
//     action_scale [0.125,0.25,0.25]x4 + [5]x4, simulation_tilt_deg 58,
//     motion_gate CLOSED, hardware_enabled false.
//   actual_runtime_flags.json: raw graph (heading_assist false), frame 57,
//     6-frame history newest first, memory zeros on reset and next_memory fed
//     back verbatim, command accel 4/3/6 decel 5/3/6, input clip box
//     [-0.8,-0.4,-0.8]..[1.2,0.4,0.8], hold_on_zero true,
//     tilt stop upright < 0.53 (gravity_z > -0.53) -> PASSIVE.
//   Servo: raw*[.5,1,1]x4+[.5]x4 -> clip scaled +-100 -> legs default + .25*
//     scaled, wheels 10*scaled. Previous RAW (unclipped) action fed back.
//
// This C++ port mirrors the delivery's Python FSM class FlatWalkY23
// (as2w_fsm.py, FSM 7b3481e) rule-for-rule. The delivery itself is SIM-ONLY:
// motion_gate CLOSED, no real-robot publisher, no hardware timeout, no hardware
// release conclusion. This file adds ONLY the deployment overlays already used
// by the accepted 1216 v2 deployment: the operator envelope .40/.20/.40, a
// 100 ms LowState-age guard (AGENTS 1.8), and an outer wheel-target guard 8.0.
// The source's own capability box (-0.8..1.2 / +-0.4 / +-0.8) is also enforced
// on the raw command before shaping.
//
#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_v449_deploy {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegJointCount = 12;
inline constexpr std::size_t FrameDim = 57;
inline constexpr std::size_t History = 6;
inline constexpr std::size_t ObsDim = FrameDim * History;  // 342
inline constexpr std::size_t ActionDim = 16;
inline constexpr std::size_t MemoryDim = 4;
using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Frame = std::array<float, FrameDim>;
using Features = std::array<float, ObsDim>;
using Memory = std::array<float, MemoryDim>;

inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
    "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

inline constexpr float StepDt = .02f;
inline constexpr float AngScale = .25f;
inline constexpr float DqScale = .05f;
inline constexpr Vector3 CmdScale{1.f, 1.f, 1.f};
inline constexpr float ActionClip = 100.f;  // clip applied to scaled action
inline constexpr float WheelScale = 10.f;
inline constexpr float LegScaleMax = .25f;
inline constexpr float LegKp = 55.f, LegKd = 2.f;
inline constexpr float WheelKp = 0.f, WheelKd = 1.f;
inline constexpr float FallGravityZ = -.53f;  // simulation_tilt_deg 58
inline constexpr float WheelFieldCap = 8.f;   // deployment outer guard (as v2)

inline constexpr std::array<float, MotorCount> ActionRatio{
    .5f, 1.f, 1.f, .5f, 1.f, 1.f, .5f, 1.f, 1.f, .5f, 1.f, 1.f,
    .5f, .5f, .5f, .5f};

inline constexpr std::array<float, MotorCount> Defaults{
    -.15f, .60f, -1.20f,
    .15f, .60f, -1.20f,
    -.15f, .60f, -1.20f,
    .15f, .60f, -1.20f,
    0.f, 0.f, 0.f, 0.f};

// Delivery action_scale = ratio * (leg .25 / wheel 10); exact expected values.
inline constexpr std::array<float, MotorCount> ExpectedActionScale{
    .125f, .25f, .25f, .125f, .25f, .25f, .125f, .25f, .25f, .125f, .25f, .25f,
    5.f, 5.f, 5.f, 5.f};

// Operator envelope for strategy 5 (same as the accepted 1216 v2 deployment:
// vx .40 / vy .20 / wz .40). The delivery's own capability box is wider
// (-0.8..1.2 / +-0.4 / +-0.8) and is enforced first as the raw input clip.
inline constexpr float HardVxCap = .40f;
inline constexpr float HardVyCap = .20f;
inline constexpr float HardWzCap = .40f;
inline constexpr float SourceVxLo = -.80f, SourceVxHi = 1.20f;
inline constexpr float SourceVyCap = .40f, SourceWzCap = .80f;

inline constexpr float CommandAccelVx = 4.f, CommandAccelVy = 3.f, CommandAccelWz = 6.f;
inline constexpr float CommandDecelVx = 5.f, CommandDecelVy = 3.f, CommandDecelWz = 6.f;

inline constexpr const char* ModelVersion = "v449-l28-d6-r1";
inline constexpr float TiltDegrees = 58.f;

struct SensorState {
    Vector3 gyro{};                             // IMU gyro, BODY frame
    std::array<float, 4> body_to_world_wxyz{};  // Hamilton wxyz
    Motors position{};                          // policy/contract order (16)
    Motors velocity{};                          // policy/contract order (16), rad/s
};

struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};                            // raw ONNX action (16)
    bool active = false;
};

struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::string policy_id;
    std::string motion_gate;
    bool hardware_enabled = false;
    float simulation_tilt_deg = TiltDegrees;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{}, action_scale{};
    float dt = StepDt;
    float vx_limit = HardVxCap;
    float vy_limit = HardVyCap;
    float wz_limit = HardWzCap;
    Vector3 command_accel{CommandAccelVx, CommandAccelVy, CommandAccelWz};
    Vector3 command_decel{CommandDecelVx, CommandDecelVy, CommandDecelWz};
    float fall_gravity_z = FallGravityZ;
    float wheel_target_clip = WheelFieldCap;
    float leg_scale = LegScaleMax;
    float wheel_scale = WheelScale;
    float action_clip = ActionClip;
};

Config load_config(const std::filesystem::path& yaml);

class Controller {
public:
    explicit Controller(Config config);

    void arm();
    void stop();
    bool armed() const { return armed_; }

    Targets step(const SensorState& sensors, const Vector3& command, float age_seconds);

    const Features& last_observation() const { return last_obs_; }
    const Motors& last_raw_action() const { return last_raw_; }
    float last_gravity_z() const { return last_gravity_z_; }
    bool entered() const { return entered_; }
    const Memory& last_memory_input() const { return last_memory_input_; }
    const Memory& last_memory_output() const { return last_memory_output_; }
    const Vector3& shaped_command() const { return shaped_command_; }

#ifdef AS2W_V449_REPLAY_TESTING
    // Offline parity only; never compiled into the field binary.
    void replay_set_last_action(const Motors& a) { last_raw_ = a; }
    void replay_set_memory(const Memory& m) { memory_ = m; }
    void replay_ignore_envelope() { replay_ignore_envelope_ = true; }
    void replay_ignore_ramp() { replay_ignore_ramp_ = true; }
    void replay_seed_history(const std::array<Frame, History>& h) {
        history_ = h;
        entered_ = true;
    }
#endif

private:
    Config config_;
    isaaclab::OrtRunner runner_;
    std::array<Frame, History> history_{};
    Motors last_raw_{};
    Features last_obs_{};
    Memory memory_{};
    Memory last_memory_input_{};
    Memory last_memory_output_{};
    Vector3 shaped_command_{};
    float last_gravity_z_ = -1.f;
    bool armed_ = false;
    bool entered_ = false;
    bool replay_ignore_envelope_ = false;
    bool replay_ignore_ramp_ = false;
};

}  // namespace as2w_v449_deploy
