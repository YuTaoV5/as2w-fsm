#pragma once

// Mode2 v6.4 rise, 50 Hz. See models/risev64m23000/source_contract.json.
// This wrapper validates the zero-command rise evaluation, including front-wheel masking.
// The training command curriculum also included glide and stop.
#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_risev64m23000_deploy {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegJointCount = 12;
inline constexpr std::size_t ObsDim = 53;
inline constexpr std::size_t ActionDim = 16;

inline constexpr std::size_t ConfigurationJointCount = 16;

using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Features = std::array<float, ObsDim>;

// deploy.yaml (BY-TYPE) order. This is the order the shared publisher uses
// for hardcoded poses and the FixSquat fold; every other policy in this tree
// uses it too.
inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FR_hip", "RL_hip", "RR_hip",
    "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
    "FL_calf", "FR_calf", "RL_calf", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

// Policy (delivery) order -> configuration order.
//   policy: FR,FL,RR,RL x (hip,thigh,calf), then FR,FL,RR,RL foot
inline constexpr std::array<std::size_t, MotorCount> Pol2Cfg{
    1, 5, 9,     // FR hip thigh calf
    0, 4, 8,     // FL
    3, 7, 11,    // RR
    2, 6, 10,    // RL
    13, 12, 15, 14};  // FR FL RR RL foot

// Delivery contract constants.
inline constexpr float StepDt = .02f;
inline constexpr float GyroScale = .25f;
inline constexpr float DqScale = .05f;
inline constexpr float LegScale = .25f;
inline constexpr float WheelScale = 5.f;
inline constexpr float WheelTargetClip = 98.47f;
inline constexpr float ActionClip = 100.f;
inline constexpr float ObsClip = 100.f;
inline constexpr float LegKp = 25.f, LegKd = .8f, WheelKd = .5f;

// Mode2 v6.4 contract: the front wheel actions (policy order 12/13 = FR/FL foot)
// are masked to zero after the clip, before the history and the targets.
inline constexpr std::array<std::size_t, 2> MaskedActionIndices{12, 13};

// Frozen Mode2 v6.4 SUPPORT_BIAS, in FR/FL/RR/RL hip, thigh, calf order.
inline constexpr std::array<float, LegJointCount> SupportBias{
    .187595397233963f, .6661548614501953f, -1.13314688205719f,
    -.186934694647789f, .6661549210548401f, -1.133676528930664f,
    .16516348719596863f, .6643236875534058f, -1.1530039310455322f,
    -.16450278460979462f, .6643238663673401f, -1.153533697128296f};

// Observation reference q (per leg hip/thigh/calf; wheel slots unused).
inline constexpr std::array<float, LegJointCount> QReference{
    0.f, .65f, -1.3f, 0.f, .65f, -1.3f,
    0.f, .65f, -1.3f, 0.f, .65f, -1.3f};

// Default posture = the delivery's quadruped ready pose, in CONFIG order
// (hips 0, thighs +0.65, calves -1.3, wheels 0). This is the A/FixStand
// target and the B-gate reference pose.
inline constexpr std::array<float, MotorCount> Defaults{
    0.f, 0.f, 0.f, 0.f,
    .65f, .65f, .65f, .65f,
    -1.3f, -1.3f, -1.3f, -1.3f,
    0.f, 0.f, 0.f, 0.f};

// Deployment posture-guard defaults (see the header comment).
inline constexpr float PostureGuardDelayS = 1.20f;   // covers the rise itself
inline constexpr float RearedGravityX = -.50f;       // < 30 deg from reared
inline constexpr float MaxRollGravityY = .60f;       // ~37 deg of roll

struct SensorState {
    Vector3 gyro{};                              // IMU gyro, BODY frame
    std::array<float, 4> body_to_world_wxyz{};
    Motors position{};                           // CONFIG order (16)
    Motors velocity{};
};
struct MotorTarget {
    float q = 0, dq = 0, kp = 0, kd = 0;
    // Deployment-side extension (inherited deviation D3, 2026-12-11): carry the
    // glide hand-overlay gravity feed-forward through to the LowCmd writer.
    // The policy itself never writes this field (stays 0 in every stage).
    float tau = 0;
};
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};    // wrapped leg action (12, policy order) + wheel target
    bool active = false;
};
struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = StepDt;
    // No motion command channel exists for this policy; the shared publisher
    // is given zeros and the controller disarms on anything else.
    float vx_limit = 0.f, vy_limit = 0.f, wz_limit = 0.f;
    float posture_guard_delay_s = PostureGuardDelayS;
    float reared_gravity_x = RearedGravityX;
    float max_roll_gravity_y = MaxRollGravityY;
};

Config load_config(const std::filesystem::path& yaml);

class Controller {
public:
    explicit Controller(Config config);

    void arm();     // clears the 16-dim action history (contract first frame)
    void stop();
    bool armed() const { return armed_; }

    // `command` must be [0,0,0]; kept in the signature so the shared
    // publisher needs no special case. Any nonzero value disarms.
    Targets step(const SensorState& sensors, const Vector3& command,
                 float age_seconds);

    // Diagnostics (publisher policy_diag.log / debug_policy.csv).
    const Features& last_observation() const { return last_obs_; }
    const Motors& last_raw_action() const { return last_raw_; }  // policy order
    float last_gravity_x() const { return last_gravity_x_; }
    float last_gravity_y() const { return last_gravity_y_; }
    bool entered() const { return entered_; }

#ifdef AS2W_RISEV64M23000_REPLAY_TESTING
    // Offline tape parity only (never compiled into the publish binary).
    void replay_inject_history(const std::array<double, MotorCount>& action) {
        for (std::size_t i = 0; i < MotorCount; ++i)
            previous_[i] = static_cast<float>(action[i]);
        entered_ = true;
    }
#endif

private:
    Config config_;
    isaaclab::OrtRunner runner_;
    std::array<float, MotorCount> previous_{};   // policy order, clipped+masked
    Motors last_raw_{};                          // policy order raw ONNX
    Features last_obs_{};
    float last_gravity_x_ = 0.f;
    float last_gravity_y_ = 0.f;
    bool armed_ = false;
    bool entered_ = false;
    int frames_ = 0;
};
}  // namespace as2w_risev64m23000_deploy
