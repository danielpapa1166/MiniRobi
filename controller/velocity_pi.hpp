#pragma once

#include "types.hpp"

namespace minirobi {
namespace ctrl {

struct VelocityGains {
    Real kp = 0;           // rad of lean setpoint per m/s of velocity error
    Real ki = 0;           // rad per (m/s)*s
    Real angle_limit = 0;  // rad, lean setpoint clamp; 0 = unlimited
};

// Outer loop: wheel velocity error -> lean angle setpoint for the inner angle
// loop. Leaning forward makes the robot accelerate forward, so a positive
// velocity error gives a positive lean setpoint. Must be much slower than the
// inner loop (and kp below about 0.38 for the default robot, docs/model.md).
class VelocityPi {
public:
    VelocityPi() = default;
    explicit VelocityPi(const VelocityGains& gains) : gains_(gains) {}

    void reset() { integral_ = 0; }
    void set_setpoint(Real velocity_ref) { setpoint_ = velocity_ref; }

    Real step(const Measurement& m, Real dt) {
        const Real error = setpoint_ - m.wheel_velocity;
        const Real candidate = integral_ + gains_.ki * error * dt;

        const Real unsaturated = gains_.kp * error + candidate;
        const Real output = clamp_symmetric(unsaturated, gains_.angle_limit);

        const bool winding_up =
            output != unsaturated && error * unsaturated > 0;
        if (!winding_up) {
            integral_ = candidate;
        }
        return output;
    }

private:
    VelocityGains gains_{};
    Real setpoint_ = 0;
    Real integral_ = 0;
};

}  // namespace ctrl
}  // namespace minirobi
