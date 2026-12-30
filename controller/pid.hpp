#pragma once

#include "types.hpp"

namespace minirobi {
namespace ctrl {

struct PidGains {
    Real kp = 0;            // N*m per rad of lean error
    Real ki = 0;            // N*m per rad*s
    Real kd = 0;            // N*m per rad/s of pitch rate
    Real torque_limit = 0;  // N*m, output clamp; 0 = unlimited
};

// PID on the lean angle. A positive lean gives a positive (forward) torque.
// The D term uses the measured pitch rate directly instead of differentiating
// the angle, so gyro data is not amplified twice.
class AnglePid {
public:
    AnglePid() = default;
    explicit AnglePid(const PidGains& gains) : gains_(gains) {}

    void reset() { integral_ = 0; }
    void set_setpoint(Real theta_ref) { setpoint_ = theta_ref; }

    Real step(const Measurement& m, Real dt) {
        const Real error = m.theta - setpoint_;
        const Real proportional = gains_.kp * error;
        const Real derivative = gains_.kd * m.theta_dot;
        const Real candidate = integral_ + gains_.ki * error * dt;

        const Real unsaturated = proportional + candidate + derivative;
        const Real output = clamp(unsaturated);

        // Anti-windup: freeze the integrator while saturated and still
        // pushing further into the limit.
        const bool winding_up =
            output != unsaturated && error * unsaturated > 0;
        if (!winding_up) {
            integral_ = candidate;
        }
        return output;
    }

private:
    Real clamp(Real value) const {
        const Real limit = gains_.torque_limit;
        if (limit <= 0) {
            return value;
        }
        if (value > limit) {
            return limit;
        }
        if (value < -limit) {
            return -limit;
        }
        return value;
    }

    PidGains gains_{};
    Real setpoint_ = 0;
    Real integral_ = 0;
};

}  // namespace ctrl
}  // namespace minirobi
