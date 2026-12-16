#include "y21_controller.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_y21_deploy {
namespace {

template <class Range> bool finite(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(), [](float x) { return std::isfinite(x); });
}

template <class T, std::size_t N> std::array<T, N> read_array(const YAML::Node& n) {
    if (!n.IsSequence() || n.size() != N)
        throw std::runtime_error("Y21 deploy.yaml array length mismatch");
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}

std::string checked_model(const std::filesystem::path& path) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_y21_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 2 || session.GetOutputCount() != 2)
        throw std::runtime_error("Y21 ONNX must expose 2 inputs (obs/memory) and 2 outputs (action/next_memory)");

    std::map<std::string, std::vector<int64_t>> inputs, outputs;
    for (std::size_t i = 0; i < 2; ++i) {
        const auto name = session.GetInputNameAllocated(i, allocator);
        const auto type = session.GetInputTypeInfo(i);
        const auto info = type.GetTensorTypeAndShapeInfo();
        if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
            throw std::runtime_error("Y21 ONNX input must be float32");
        inputs[std::string(name.get())] = info.GetShape();
    }
    for (std::size_t i = 0; i < 2; ++i) {
        const auto name = session.GetOutputNameAllocated(i, allocator);
        const auto type = session.GetOutputTypeInfo(i);
        const auto info = type.GetTensorTypeAndShapeInfo();
        if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
            throw std::runtime_error("Y21 ONNX output must be float32");
        outputs[std::string(name.get())] = info.GetShape();
    }
    const auto shape_ok = [](const std::vector<int64_t>& s, std::size_t dim) {
        return s.size() == 2 && (s[0] == 1 || s[0] == -1) &&
               static_cast<std::size_t>(s[1]) == dim;
    };
    if (inputs.size() != 2 || outputs.size() != 2 ||
        !inputs.count("obs") || !inputs.count("memory") ||
        !outputs.count("action") || !outputs.count("next_memory") ||
        !shape_ok(inputs["obs"], ObsDim) ||
        !shape_ok(inputs["memory"], MemoryDim) ||
        !shape_ok(outputs["action"], ActionDim) ||
        !shape_ok(outputs["next_memory"], MemoryDim))
        throw std::runtime_error("Y21 ONNX tensor contract mismatch");
    return path.string();
}

bool allowed_memory_flag(float s) {
    for (float v : {0.f, -1.f, -33.f, -49.f, -65.f})
        if (std::abs(s - v) < 1e-6f) return true;
    return false;
}

}  // namespace

Config load_config(const std::filesystem::path& path) {
    const auto root = YAML::LoadFile(path.string());
    Config c;
    c.onnx = std::filesystem::absolute(path.parent_path() / root["policy_file"].as<std::string>());
    c.model_version = root["model_version"].as<std::string>();
    c.joint_names = read_array<std::string, MotorCount>(root["joint_names"]);
    c.defaults = read_array<float, MotorCount>(root["default_joint_pos"]);
    c.stiffness = read_array<float, MotorCount>(root["stiffness"]);
    c.damping = read_array<float, MotorCount>(root["damping"]);
    c.dt = root["step_dt"].as<float>();
    c.vx_limit = root["vx_limit"].as<float>();
    c.vy_limit = root["vy_limit"].as<float>();
    c.wz_limit = root["wz_limit"].as<float>();
    c.command_accel = read_array<float, 3>(root["command_accel"]);
    c.command_decel = read_array<float, 3>(root["command_decel"]);
    c.fall_gravity_z = root["fall_gravity_z"].as<float>();
    c.wheel_target_clip = root["wheel_target_clip"].as<float>();
    c.initial_memory_flag = root["initial_memory_flag"].as<float>();
    c.leg_scale = root["leg_scale"].as<float>();
    c.wheel_scale = root["wheel_scale"].as<float>();
    c.action_clip = root["action_clip"].as<float>();

    if (c.model_version != ModelVersion ||
        root["observation_size"].as<int>() != static_cast<int>(ObsDim) ||
        root["action_size"].as<int>() != static_cast<int>(ActionDim) ||
        root["memory_size"].as<int>() != static_cast<int>(MemoryDim) ||
        std::abs(c.dt - StepDt) > 1e-6f ||
        !finite(c.defaults) || !finite(c.stiffness) || !finite(c.damping) ||
        !std::isfinite(c.vx_limit) || c.vx_limit <= 0.f || c.vx_limit > HardVxCap + 1e-6f ||
        !std::isfinite(c.vy_limit) || c.vy_limit < 0.f || c.vy_limit > HardVyCap + 1e-6f ||
        !std::isfinite(c.wz_limit) || c.wz_limit < 0.f || c.wz_limit > HardWzCap + 1e-6f ||
        !finite(c.command_accel) || !finite(c.command_decel) ||
        std::abs(c.command_accel[0] - CommandAccelVx) > 1e-6f ||
        std::abs(c.command_accel[1] - CommandAccelVy) > 1e-6f ||
        std::abs(c.command_accel[2] - CommandAccelWz) > 1e-6f ||
        std::abs(c.command_decel[0] - CommandDecelVx) > 1e-6f ||
        std::abs(c.command_decel[1] - CommandDecelVy) > 1e-6f ||
        std::abs(c.command_decel[2] - CommandDecelWz) > 1e-6f ||
        std::abs(c.fall_gravity_z - FallGravityZ) > 1e-6f ||
        std::abs(c.wheel_target_clip - WheelFieldCap) > 1e-6f ||
        !allowed_memory_flag(c.initial_memory_flag) ||
        std::abs(c.leg_scale - LegScaleMax) > 1e-6f ||
        std::abs(c.wheel_scale - WheelScale) > 1e-6f ||
        std::abs(c.action_clip - ActionClip) > 1e-6f)
        throw std::runtime_error("Y21 deploy contract mismatch");

    for (std::size_t i = 0; i < MotorCount; ++i) {
        if (c.joint_names[i] != JointOrder[i] ||
            std::abs(c.defaults[i] - Defaults[i]) > 1e-5f ||
            std::abs(c.stiffness[i] - (i < LegJointCount ? LegKp : WheelKp)) > 1e-5f ||
            std::abs(c.damping[i] - (i < LegJointCount ? LegKd : WheelKd)) > 1e-5f)
            throw std::runtime_error("Y21 joint/default/gain contract mismatch");
    }
    return c;
}

Controller::Controller(Config config)
    : config_(std::move(config)), runner_(checked_model(config_.onnx)) {}

void Controller::arm() {
    for (auto& f : history_) f.fill(0.f);
    last_raw_.fill(0.f);
    last_obs_.fill(0.f);
    memory_ = {0.f, 0.f, 0.f, config_.initial_memory_flag};
    last_memory_input_ = memory_;
    last_memory_output_ = memory_;
    shaped_command_.fill(0.f);
    last_gravity_z_ = -1.f;
    entered_ = false;
    armed_ = true;
}

void Controller::stop() {
    arm();
    armed_ = false;
}

Targets Controller::step(const SensorState& s, const Vector3& command, float age_seconds) {
    if (!armed_) return {};
#if defined(AS2W_Y21_REPLAY_TESTING)
    const bool invalid_command = !replay_ignore_envelope_ &&
        (std::abs(command[0]) > config_.vx_limit * 1.00002f ||
         std::abs(command[1]) > config_.vy_limit * 1.00002f ||
         std::abs(command[2]) > config_.wz_limit * 1.00002f);
#else
    const bool invalid_command =
        std::abs(command[0]) > config_.vx_limit * 1.00002f ||
        std::abs(command[1]) > config_.vy_limit * 1.00002f ||
        std::abs(command[2]) > config_.wz_limit * 1.00002f;
#endif
    if (!finite(command) || invalid_command ||
        !std::isfinite(age_seconds) || age_seconds < 0.f || age_seconds > .05f ||
        !finite(s.gyro) || !finite(s.body_to_world_wxyz) ||
        !finite(s.position) || !finite(s.velocity)) {
        stop();
        return {};
    }
    const auto& q = s.body_to_world_wxyz;
    const float norm2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if (norm2 < .81f || norm2 > 1.21f) { stop(); return {}; }
    const float inv = 1.f / std::sqrt(norm2);
    const float w = q[0] * inv, x = q[1] * inv, y = q[2] * inv, z = q[3] * inv;
    const float grav_b[3] = {-2.f * (x*z - w*y), -2.f * (y*z + w*x),
                             2.f * (x*x + y*y) - 1.f};
    last_gravity_z_ = grav_b[2];
    if (grav_b[2] > config_.fall_gravity_z) { stop(); return {}; }

    // ---- deployment command shaper (mix/v2 conf_validate.py rates) --------
    Vector3 cmd = command;
    if (!replay_ignore_ramp_) {
        for (std::size_t i = 0; i < 3; ++i) {
            const float delta = command[i] - shaped_command_[i];
            const bool speeding_up = shaped_command_[i] * command[i] >= 0.f &&
                std::abs(command[i]) > std::abs(shaped_command_[i]);
            const float rate = speeding_up ? config_.command_accel[i]
                                           : config_.command_decel[i];
            const float step = std::clamp(delta, -rate * config_.dt, rate * config_.dt);
            shaped_command_[i] += step;
            cmd[i] = shaped_command_[i];
        }
    } else {
        shaped_command_ = command;
    }

    // ---- newest frame (57), policy order ---------------------------------
    Frame frame{};
    for (std::size_t i = 0; i < 3; ++i) frame[i] = s.gyro[i] * AngScale;
    for (std::size_t i = 0; i < 3; ++i) frame[3 + i] = grav_b[i];
    for (std::size_t i = 0; i < 3; ++i) frame[6 + i] = cmd[i] * CmdScale[i];
    for (std::size_t i = 0; i < MotorCount; ++i)
        frame[9 + i] = s.position[i] - Defaults[i];
    for (std::size_t i = 0; i < 4; ++i) frame[9 + LegJointCount + i] = 0.f;  // wheel q
    for (std::size_t i = 0; i < MotorCount; ++i)
        frame[25 + i] = s.velocity[i] * DqScale;  // wheel dq KEPT
    for (std::size_t i = 0; i < MotorCount; ++i)
        frame[41 + i] = last_raw_[i];

    // ---- history: 6 frames newest first ----------------------------------
    if (!entered_) {
        history_.fill(frame);
        entered_ = true;
    } else {
        for (std::size_t k = History - 1; k > 0; --k) history_[k] = history_[k - 1];
        history_[0] = frame;
    }
    Features obs{};
    for (std::size_t k = 0; k < History; ++k)
        for (std::size_t i = 0; i < FrameDim; ++i)
            obs[k * FrameDim + i] = history_[k][i];
    last_obs_ = obs;

    // ---- policy (obs + memory -> action + next_memory) -------------------
    last_memory_input_ = memory_;
    std::vector<float> obs_vec(obs.begin(), obs.end());
    std::vector<float> mem_vec(memory_.begin(), memory_.end());
    auto output = runner_.forward({{"obs", std::move(obs_vec)},
                                   {"memory", std::move(mem_vec)}});
    const auto& action = output.at("action");
    const auto& next = output.at("next_memory");
    if (action.size() != ActionDim || next.size() != MemoryDim ||
        !finite(action) || !finite(next)) {
        stop();
        return {};
    }
    Memory next_memory{};
    for (std::size_t i = 0; i < MemoryDim; ++i) next_memory[i] = next[i];
    last_memory_output_ = next_memory;
    memory_ = next_memory;  // verbatim; never rewrite s every frame

    Motors clipped{};
    for (std::size_t i = 0; i < MotorCount; ++i) {
        clipped[i] = std::clamp(action[i], -config_.action_clip, config_.action_clip);
        last_raw_[i] = clipped[i];
    }

    Targets result;
    result.active = true;
    for (std::size_t i = 0; i < LegJointCount; ++i)
        result.motors[i] = {Defaults[i] + clipped[i] * LegScalePolicy[i],
                            0.f, LegKp, LegKd};
    for (std::size_t i = 0; i < 4; ++i) {
        double dq = static_cast<double>(clipped[LegJointCount + i]) * config_.wheel_scale;
#if !defined(AS2W_Y21_REPLAY_TESTING)
        dq = std::clamp(dq, -static_cast<double>(config_.wheel_target_clip),
                        static_cast<double>(config_.wheel_target_clip));
#endif
        result.motors[LegJointCount + i] = {0.f, static_cast<float>(dq), WheelKp, WheelKd};
    }
    result.action = clipped;
    return result;
}

}  // namespace as2w_y21_deploy
