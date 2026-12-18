#pragma once
#include <algorithm>
#include <array>
#include "parking_capture.hpp"
#include <cmath>
#include <cstdint>

namespace mode2 {
// Inputs are mapped rear-wheel joint rates (forward positive), never CENet.
// One new feedback sample per 50 Hz policy tick. The caller owns freshness.
struct AdaptiveParking {
    enum class Mode { Off, Velocity, VelocityPosition, T1, Damped, Strong, Slow, Travel, T1Motor, TravelMotor, Filtered, Mild, MildMotor, Guard, GuardMotor, GuardMild, GuardFilteredMotor, QuietGuard, Staged, OscillationAware };
    enum class Phase { Bypass, Acquire, Observe, Ramp, Settle, Hold, Disturbed };
    struct Sample { double dx{}, dt{}; };
    struct Window { double speed{}, direction{}, dx{}; };
    Phase phase{};
    ParkingCapture capture{};
    double wheel_blend() const { return oscillation_aware ? capture.blend : 1.; }
    float soften(float target, float w) const {
        const bool periodic=capture.trigger==ParkingCapture::Trigger::Reversals;
        const float excess=std::max(0.f,std::abs(w)-(periodic ? .65f : .72f));
        if (w*(target-w)<=0.f || excess<=0.f) return target;
        const float gain=periodic ? 8.f*float(capture.blend) : 6.f;
        return target-std::copysign(std::min(std::abs(target-w),gain*excess),w);
    }
    double target{}, position{}, out{}, distance{};
    Window fast{}, slow{};
    int updates{}, clips{}, last_event{};
    bool saturated{};
    void reset() { *this = {}; }

    double step(Mode mode, bool eligible, double left, double right, double yaw_rate, double dt, double pitch_rate=0.) {
        if (mode==Mode::Off || !eligible || !(dt>0 && dt<=.05) ||
            !std::isfinite(left) || !std::isfinite(right) || !std::isfinite(yaw_rate) || !std::isfinite(pitch_rate)) {
            reset();
            return 0;
        }
        oscillation_aware = mode==Mode::OscillationAware;
        last_event=0;
        const double v=.043*(left+right);
        if (mode==Mode::QuietGuard) {
            // Acquire only on a continuous low-speed interval. Never limit
            // wheel acceleration during commanded motion or braking.
            const auto peak=std::max(std::abs(left),std::abs(right));
            if (peak>=1.25 || std::abs(yaw_rate)>=.12) {
                reset();
                return 0;
            }
            if (phase!=Phase::Hold) {
                phase=Phase::Acquire;
                age=peak<.98 && std::abs(yaw_rate)<.05 ? age+dt : 0;
                if (age+1e-6<.50) return 0;
            }
        }
        if (mode>=Mode::T1) {
            // T1's axis gate, displacement feedback and expanding command bound.
            // Adapted damping uses the same two measured wheels, no estimated vx.
            if (std::abs(v)>=.30) { reset(); return 0; }
            const bool ref=mode==Mode::T1 || mode==Mode::T1Motor;
            const bool mild=mode==Mode::Mild || mode==Mode::MildMotor || mode==Mode::GuardMild;
            const double kp=mode==Mode::QuietGuard ? .50 : ref ? .05 : mild ? .25 : mode==Mode::Strong ? .80 : mode==Mode::Slow ? .20 : .45;
            const double kd=(ref || mode>=Mode::Travel) ? 0. : mode==Mode::Slow ? .25 : .4;
            const double max_dx=ref ? 10. : .080/kp;
            distance=std::clamp(distance+v*dt,-max_dx,max_dx);
            fast.speed+=dt/(.25+dt)*(v-fast.speed);
            const double bound=std::min(ref ? .5 : .08,.005+.5*std::abs(distance));
            // Filter the wheel displacement used by feedback, not the accumulated distance.
            filtered+=dt/(.35+dt)*(distance-filtered);
            position=-kp*((mode==Mode::Filtered || mode==Mode::Guard || mode>=Mode::GuardFilteredMotor) ? filtered : distance);
            target=std::clamp(position-kd*fast.speed,-bound,bound);
            if (oscillation_aware) {
                phase=capture.update(left,right,yaw_rate,pitch_rate,dt) ? Phase::Hold : Phase::Acquire;
                last_event=static_cast<int>(capture.trigger);
            } else if (mode==Mode::Staged) {
                // Disarm only the wheel overlay when speed leaves the quiet band.
                const double peak=std::max(std::abs(left),std::abs(right));
                if (peak>=1.20 || std::abs(yaw_rate)>=.12) {
                    phase=Phase::Acquire;
                    age=0;
                } else if (phase!=Phase::Hold) {
                    age=peak<.72 && std::abs(yaw_rate)<.05 ? age+dt : 0;
                    phase=age+1e-6>=.6 ? Phase::Hold : Phase::Acquire;
                }
            } else phase=Phase::Hold;
            if (ref || mode>=Mode::Travel) out=target;
            else slew(target,dt);
            return out;
        }
        if (std::abs(v)>=.15 || std::abs(yaw_rate)>=.05) {
            phase=Phase::Disturbed;
            target=position=distance=0;
            age=0;
            clear_samples();
        }
        if (phase==Phase::Disturbed) {
            slew(0,dt);
            if (out==0) phase=Phase::Acquire;
            return out;
        }
        if (phase==Phase::Bypass) phase=Phase::Acquire;
        if (phase==Phase::Acquire || phase==Phase::Settle) {
            age+=dt;
            if (age+1e-6 >= (phase==Phase::Acquire ? .2 : .3)) {
                phase=Phase::Observe;
                age=0;
            }
            return out;
        }
        if (phase==Phase::Ramp) return ramp(dt);

        buf[next]={v*dt,dt};
        next=(next+1)%N;
        count=std::min(N,count+1);
        fast=window(30);
        slow=window(80);
        const bool large=count>=30 && std::abs(fast.speed)>=.030 && fast.direction>=.80;
        const bool small=count>=80 && std::abs(slow.speed)>=.006 && slow.direction>=.65;
        int sign=slow.speed>0 ? 1 : -1;
        same=small ? (same*sign>0 ? sign*std::min(20,std::abs(same)+1) : sign) : 0;
        if (large || (std::abs(same)>=20 && sign*window(N).dx>=.015)) {
            // Remove position feedback before making a decision about persistent bias.
            if (position==0 && out==target) {
                const double cap=large ? .030 : .005;
                double delta=std::clamp(large ? -.50*fast.speed : -.25*slow.speed,-cap,cap);
                const double proposed=target+delta;
                clips=std::abs(proposed)>.080 ? clips+1 : 0;
                saturated |= clips>=2;
                target=proposed*target<0 ? 0 : std::clamp(proposed,-.080,.080);
                ++updates;
                last_event=large ? 1 : 2;
            } else last_event=3;
            distance=position=0;
            clear_samples();
            phase=Phase::Ramp;
            return ramp(dt);
        }
        if (phase==Phase::Hold) {
            distance+=v*dt;
            if (mode==Mode::VelocityPosition) {
                const double p=.05*std::max(0.,std::abs(distance)-.015);
                position=-std::copysign(std::min(.005,p),distance);
            }
            slew(std::clamp(target+position,-.080,.080),dt);
        } else {
            age=count>=80 && std::abs(slow.speed)<.006 ? age+dt : 0;
            if (age+1e-6>=1.) {
                phase=Phase::Hold;
                distance=0;
                age=0;
            }
        }
        return out;
    }

private:
    bool oscillation_aware{};
    static constexpr int N=160;
    std::array<Sample,N> buf{};
    int count{}, next{}, same{};
    double age{}, filtered{};
    void clear_samples() { count=next=same=0; fast=slow={}; age=0; }
    Window window(int size) const {
        double path=0, dx=0, time=0;
        for(int i=1;i<=std::min(size,count);++i) {
            const auto& s=buf[(next+N-i)%N];
            dx+=s.dx;
            path+=std::abs(s.dx);
            time+=s.dt;
        }
        return {dx/time, path>1e-12 ? std::abs(dx)/path : 0., dx};
    }
    void slew(double goal,double dt) {
        out=std::abs(goal-out)<=.08*dt ? goal : out+std::copysign(.08*dt,goal-out);
    }
    double ramp(double dt) {
        slew(target,dt);
        if (out==target) phase=Phase::Settle;
        return out;
    }
};
}
