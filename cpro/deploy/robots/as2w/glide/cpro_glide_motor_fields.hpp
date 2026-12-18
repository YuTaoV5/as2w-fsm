#pragma once

#include "glide_hand_controller.hpp"

namespace as2w_v49_glide {

// Configuration order from 1203 r152_measured.map. The owning process
// supplies its checked map and keeps its existing mode fields and CRC.
struct MotorAxis {
    std::size_t index = 0;
    float sign = 1.f;
    float zero = 0.f;
};
using MotorMapping = std::array<MotorAxis, MotorCount>;

template<class HgLowCmd>
bool write_motor_fields(HgLowCmd& packet, const MotorMapping& map, const Targets& targets) {
    if (!targets.active) return false;
    auto& motors = packet.motor_cmd();
    std::array<bool, MotorCount> occupied{};
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const auto& axis = map[i];
        if (axis.index >= MotorCount || axis.index >= motors.size() || occupied[axis.index]
            || (axis.sign != -1.f && axis.sign != 1.f) || !std::isfinite(axis.zero))
            return false;
        occupied[axis.index] = true;
        const auto& value = targets.motors[i];
        if (!(as2w::glide_v49::finite(std::array<float, 5>{value.q, value.dq, value.kp,
                                                         value.kd, value.tau})
              && value.kp >= 0.f && value.kd >= 0.f))
            return false;
    }
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const auto& axis = map[i];
        const auto& value = targets.motors[i];
        auto& out = motors[axis.index];
        out.mode() = 0x01;
        out.q() = i < LegJointCount ? axis.sign * value.q + axis.zero : 0.f;
        out.dq() = axis.sign * value.dq;
        out.kp() = value.kp;
        out.kd() = value.kd;
        out.tau() = axis.sign * value.tau;
    }
    return true;
}

}  // namespace as2w_v49_glide
