#pragma once
#include <algorithm>
#include <cmath>

namespace mode2 {
// U (postprocessing V1.1). Runs at the policy rate only after parking eligibility.
// Wheel rates in rad/s, task gyro rates in rad/s, times in seconds.
struct ParkingCapture {
    enum class Trigger { None, Quiet, Reversals };
    Trigger trigger{};
    double blend{};
    int reversals{};

    bool update(double left, double right, double yaw, double pitch, double dt) {
        const double peak = std::max(std::abs(left), std::abs(right));
        // Preserve S when a conventional quiet interval is available.
        if (std::abs(yaw)>=.12 || std::abs(pitch)>=.16 ||
            peak>=(blend>=1. ? 1.20 : 2.50)) {
            *this = {};
            return false;
        }
        if (trigger==Trigger::None) {
            quiet_s=peak<.72 && std::abs(yaw)<.05 ? quiet_s+dt : 0.;
            if (quiet_s+1e-6>=.60) {
                trigger=Trigger::Quiet;
                blend=1.;
            } else {
                if (std::abs(yaw)>=.08 || std::abs(pitch)>=.13) {
                    direction=reversals=0;
                    span_s=since_s=0.;
                    return false;
                }
                observe((left+right)*.5, dt);
                if (reversals<3 || span_s+1e-6<1.2) return false;
                trigger=Trigger::Reversals;
            }
        }
        blend=std::min(1.,blend+dt/.35);
        return true;
    }

private:
    int direction{};
    double quiet_s{}, since_s{}, span_s{};

    void observe(double speed, double dt) {
        since_s+=dt;
        span_s+=dt;
        if (since_s>1.2+1e-6) {
            direction=reversals=0;
            span_s=0.;
        }
        if (std::abs(speed)<.32) return;  // Schmitt band around zero
        const int sign=speed>0 ? 1 : -1;
        if (sign==direction) return;
        if (!direction || since_s<.18-1e-6) {
            reversals=0;
            span_s=0.;
        } else ++reversals;
        direction=sign;
        since_s=0.;
    }
};
}
