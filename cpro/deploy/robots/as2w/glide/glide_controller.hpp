#pragma once

// Mode2 V1.4-5000 two-leg rear-wheel glide controller.
//
// The ONNX includes Actor and CENet. It uses a 50-value observation, 10
// observation frames (oldest first), and a longitudinal/lateral/yaw command.
// It returns 16 issued and raw actions and the three CENet outputs.
// The controller runs at 50 Hz, controls
// rear-leg pitch and rear-wheel speed, and holds the masked front-leg axes
// at configured targets. The caller supplies sensor state and applies the
// returned motor targets and gains in JointOrder.
//
// When parking, this build keeps yaw braking and heading hold and
// runs the U encoder loop only while the dispatcher owns parking.
#include "adaptive_parking.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "hand_envelope.hpp"
#include "v49_ort_runner.hpp"

namespace as2w_v49_glide {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegJointCount = 12;
inline constexpr std::size_t ObsDim = 50;
inline constexpr std::size_t HistoryLen = 10;
inline constexpr std::size_t ActionDim = 16;
inline constexpr std::size_t CommandDim = 3;
inline constexpr std::size_t CENetDim = 3;

using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Features = std::array<float, ObsDim>;
using History = std::array<Features, HistoryLen>;
using CENetOutput = std::array<float, CENetDim>;

// deploy.yaml (BY-TYPE) order -- the order the shared publisher uses for
// hardcoded poses and the FixSquat fold.
inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FR_hip", "RL_hip", "RR_hip",
    "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
    "FL_calf", "FR_calf", "RL_calf", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

// Policy (delivery) order -> configuration order.
inline constexpr std::array<std::size_t, MotorCount> Pol2Cfg{
    1, 5, 9,     // FR hip thigh calf
    0, 4, 8,     // FL
    3, 7, 11,    // RR
    2, 6, 10,    // RL
    13, 12, 15, 14};  // FR FL RR RL foot

// ---- delivered constants (config/contract.json) -------------------------
inline constexpr float StepDt = .02f;
inline constexpr float GyroScale = .25f;
inline constexpr float DqScale = .05f;
inline constexpr float LegScale = .25f;          // leg_action_scale_rad
inline constexpr float WheelScale = 1.f;         // wheel_action_scale_rad_s
inline constexpr float WheelTargetClip = 98.47f; // speed_limits_rad_s[12:]
inline constexpr float WheelActionClip = 20.f;   // remask clip on issued[12:]
inline constexpr float LegKp = 25.f, LegKd = .8f, WheelKd = .5f;
// Mode2 V1.4 gains in policy order, FR / FL, each roll, pitch and calf pitch.
inline constexpr std::array<float, 6> FrontKp{4.0f, 2.0f, 25.0f, 4.0f, 2.0f, 25.0f};

// task_in_body_quaternion_wxyz: fixed task frame in the asset base_link.
inline constexpr std::array<float, 4> TaskInBody{0.7058267388612773f, 4.936907467804278e-05f, 0.7083845070661923f, 4.919081746296822e-05f};

// observation q reference (pose_reference_rad), policy order legs only.
inline constexpr std::array<float, LegJointCount> PoseReference{0.0f, 2.2499903918037076f, -1.4029259094475115f, 0.0f, 2.2499903918037076f, -1.4029259094475115f, 0.0f, 2.1249048223706186f, -0.9948376736367679f, 0.0f, 2.1249048223706186f, -0.9948376736367679f};

// pd_target_reference_rad: the fixed PD target of the masked leg axes.
inline constexpr std::array<float, LegJointCount> PdReference{0.0028467556640835293f, 2.5221528802843403f, -1.4848685036613543f, -0.0028467556640835775f, 2.522153686306865f, -1.4848684391795524f, -0.002497093903971729f, 2.0563177341912975f, -0.5852730337057546f, 0.0024894461939697255f, 2.056579172820821f, -0.5864770707596194f};

// masked_ids / active_ids (policy order).
inline constexpr std::array<std::size_t, 10> MaskedIds{0, 1, 2, 3, 4, 5, 6, 9, 12, 13};
inline constexpr std::array<std::size_t, 6> ActiveIds{7, 8, 10, 11, 14, 15};

// Delivered timing of the outer wrapper.
inline constexpr float TakeoverWaitS = 2.f;
inline constexpr float YawBudgetRad = .02617993877991494f;       // 1.5 deg
inline constexpr float YawTravelLimitRad = .03490658503988659f;  // 2 deg
inline constexpr float MinBrakeDecelRadS2 = 3.f;
inline constexpr float BrakeMaxS = 1.5f;
inline constexpr float BrakeQuietRadS = .12f;
inline constexpr float BrakeQuietS = .12f;
inline constexpr float ParkQuietSpeedMps = .03f;
inline constexpr float ParkAnchorS = .24f;
inline constexpr float ParkFilterTauS = .20f;
inline constexpr float ParkVxGain = .50f;
inline constexpr float ParkVxLimit = .04f;
inline constexpr float ParkWzLimit = .20f;
inline constexpr float ZeroIntentEps = 1e-4f;

struct SensorState {
    Vector3 gyro{};                              // IMU gyro, BODY frame
    std::array<float, 4> body_to_world_wxyz{};
    Motors position{};                           // CONFIG order (16)
    Motors velocity{};                           // CONFIG order (16)
    // World-frame rear-axle XY travel for the parking anchor, and the world
    // horizontal root velocity for the parking quiet gate. Only consumed when
    // Config::park_position_hold is on AND pose_valid is true.
    std::array<float, 2> axle_xy{};
    std::array<float, 2> world_velocity_xy{};
    bool pose_valid = false;
};

struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0, tau = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};       // applied action in configuration order (diagnostics)
    Vector3 command{};     // wrapped command actually fed to the actor
    HandEnvelopeResult hand_envelope{};
    bool active = false;
};

struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = StepDt;
    float vx_limit = .5f, vy_limit = 0.f, wz_limit = .5f;
    bool park_position_hold = false;
};

Config load_config(const std::filesystem::path& yaml);

enum class IntentPath { Joystick, Hand, Zero, Parking };

class Controller {
public:
    explicit Controller(Config config);

    // Clears the action history, re-initialises the 10x50 observation history
    // from the NEXT sensor frame, resets the 2 s takeover wait, the heading
    // wrap and the whole parking state.
    void arm();
    void stop();
    bool armed() const { return armed_; }

    Targets step(const SensorState& sensors, const Vector3& intent,
                 float age_seconds);
    Targets step(const SensorState& sensors, const Vector3& intent,
                 float age_seconds, IntentPath path, bool capture_heading,
                 const HandMotionSample* hand_motion = nullptr, float parking_dt = 0.f);
    const mode2::AdaptiveParking& longitudinal() const { return longitudinal_; }


    // Diagnostics.
    const Features& last_observation() const { return last_obs_; }
    const History& last_history() const { return history_; }
    const Motors& last_raw_action() const { return last_raw_; }   // policy order
    const Motors& last_issued_action() const { return last_issued_; }
    const Vector3& last_wrapped_command() const { return last_cmd_; }
    const CENetOutput& last_cenet_output() const { return last_cenet_; }
    float last_yaw() const { return yaw_; }
    float last_yaw_rate() const { return yaw_rate_; }
    float last_gravity_x() const { return last_gravity_x_; }
    float last_gravity_y() const { return last_gravity_y_; }
    bool braking() const { return parking_.braking; }
    bool anchored() const { return parking_.anchored; }
    int frames() const { return frames_; }

private:
    struct Parking {
        float yaw_reference = 0.f;
        float release_yaw = 0.f;
        float brake_command = 0.f;
        float ramp_deceleration = MinBrakeDecelRadS2;
        float previous_wz = 0.f;
        float brake_age = 0.f;
        float yaw_quiet_age = 0.f;
        float anchor_age = 0.f;
        float anchor_xy[2] = {0.f, 0.f};
        float anchor_yaw = 0.f;
        float park_age = 0.f;
        float filtered_error = 0.f;
        bool previous_turn = false;
        bool braking = false;
        bool anchored = false;
    };

    bool build_observation(const SensorState& s, Features& obs);
    void wrapped_command(int step_index, float yaw, float yaw_rate,
                         const std::array<float, 2>& axle, float planar_speed,
                         const Vector3& intent, Vector3& out);

    Config config_;
    as2w_v49_ort::OrtRunner runner_;
    Motors previous_{};        // policy order, masked + wheel-clipped issued
    Motors last_raw_{};
    Motors last_issued_{};
    Features last_obs_{};
    History history_{};
    Vector3 last_cmd_{};
    CENetOutput last_cenet_{};
    float heading_ = 0.f;
    float yaw_ = 0.f;
    float yaw_rate_ = 0.f;
    float last_gravity_x_ = 0.f;
    float last_gravity_y_ = 0.f;
    mode2::AdaptiveParking longitudinal_{};
    Parking parking_{};
    HandEnvelope hand_envelope_;
    bool wrapper_last_turn_ = false;
    bool history_ready_ = false;
    bool armed_ = false;
    int frames_ = 0;
};
}  // namespace as2w_v49_glide
