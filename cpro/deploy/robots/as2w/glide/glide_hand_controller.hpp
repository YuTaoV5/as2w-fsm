#pragma once

#include <cstdint>
#include <iosfwd>

#include "automatic_hand.hpp"

namespace as2w_v49_glide {
enum class Authority { Inactive, Parking, Joystick, Hand };
enum class Handoff { None, Manual, Released, Interlock, FeedbackStale, Protected };
// Unitree wireless digital button word, not the analog R2 trigger sample.
inline constexpr uint16_t R2ButtonMask = uint16_t{1} << 4;

struct RemoteSample {
    Vector3 sticks{};
    Vector3 joystick{};
    uint16_t buttons = 0;  // original radio digital button word
    bool valid = false;
    float age_seconds = -1.f;
};

struct Dispatch {
    Authority authority = Authority::Inactive;
    Handoff handoff = Handoff::None;
    auto_hand::Mode hand_mode = auto_hand::Mode::Shadow;
    bool r2_toggled = false;
    auto_hand::Decision hand{};
    Vector3 selected{};
    double arm_pitch_rate{};
    std::array<float, 2> rear_wheel_dq{};
    float cenet_vx = 0.f;
    int parking_phase{}, parking_trigger{};
    double parking_distance{}, parking_vx{}, parking_blend{};
};

struct GlideFrame {
    Targets nominal;
    Targets motors;
    Dispatch dispatch;
};

auto_hand::Mode load_auto_hand_mode(const std::filesystem::path& yaml);

class GlideHandController {
public:
    explicit GlideHandController(Config config, auto_hand::Mode mode = auto_hand::Mode::Shadow);
    void arm();
    void stop();

    GlideFrame step(const SensorState& sensor, const RemoteSample& remote,
                    float feedback_age_s, float dt_s, bool motion_permitted);

    // The caller passes the owning writer's current, accepted feedback.
    Targets motor_targets(const GlideFrame& frame, const SensorState& sensor,
                          const RemoteSample& remote, float feedback_age_s,
                          float frame_age_s, bool motion_permitted) const;

    const Controller& policy() const { return policy_; }

private:
    Controller policy_;
    const auto_hand::Mode startup_mode_;
    auto_hand::Mode mode_;
    bool r2_armed_ = false;
    auto_hand::Guidance hand_;
    const float vx_limit_, wz_limit_;
    Authority prior_ = Authority::Inactive;
};

void write_glide_hand_csv_header(std::ostream& stream);
void write_glide_hand_csv(std::ostream& stream, uint64_t monotonic_ns, uint32_t lowstate_tick,
                         const RemoteSample& remote, const GlideFrame& frame);
}  // namespace as2w_v49_glide
