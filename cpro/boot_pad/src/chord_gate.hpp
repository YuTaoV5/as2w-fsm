#pragma once
#include <cmath>
#include <cstdint>

namespace cpro {

// Raw DualSense sample validation for the Create+Options handover chord.
//
// This class deliberately has NO long-press timer. `held()` reports whether a
// validated chord is currently held; Guard owns the single 2000 ms timer. Using
// PadGate::pulse() as Guard's `chord` input would put two timers in series
// (2 s gate + 2 s guard == about 4 s) and is therefore not an integration path.
//
// Only the bit mapping verified on this CPRO DualSense is accepted:
//   KEY_LEFTCTRL (Create) = bit 8, KEY_LEFTALT (Options) = bit 9.
// The device must first be observed connected, neutral and fully released.
// Any disconnect, sample gap (> 50 ms), non-neutral stick/trigger, extra key,
// time step into the past, or wrong chord releases the arming state and requires
// a new complete release before a chord can be validated again.
//
// This is pure input logic. It never opens /dev/input and never talks to the
// robot, a DDS writer or a controller-mode service.
struct PadFrame {
    bool connected = false;
    uint32_t keys = 0;
    // Axes 0,1,2,5 are sticks and idle around 128; 3,4 are triggers idle at 0
    // on the verified controller. Keep the raw values in the caller's units.
    int axes[6] = {128, 128, 128, 0, 0, 128};
};

class ChordGate {
    int64_t last_ = -1;
    bool armed_ = false;

public:
    // Returns true only while a previously released, neutral controller holds
    // exactly Create+Options continuously with neutral sticks/triggers.
    bool held(int64_t now_ms, bool connected, uint32_t keys, const int (&axes)[6]) {
        const bool gap = last_ >= 0 && (now_ms <= last_ || now_ms - last_ > 50);
        last_ = now_ms;

        bool neutral = true;
        for (int i : {0, 1, 2, 5})
            neutral &= std::abs(static_cast<float>(axes[i]) - 127.5f) <= 10.2f;
        neutral &= axes[3] >= 0 && axes[3] < 10;
        neutral &= axes[4] >= 0 && axes[4] < 10;

        if (gap || !connected || !neutral) {
            armed_ = false;
            return false;
        }
        if (keys == 0) {
            armed_ = true;
            return false;
        }
        constexpr uint32_t pair = (1u << 8) | (1u << 9);
        if (keys != pair) {
            armed_ = false;
            return false;
        }
        // A chord that is already down when connectivity returns (or at first
        // observation) is not accepted until all keys have been released.
        return armed_;
    }

    bool armed() const { return armed_; }
};

}  // namespace cpro
