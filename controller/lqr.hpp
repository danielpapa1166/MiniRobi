#pragma once

#include "types.hpp"

namespace minirobi {
namespace ctrl {

struct LqrGains {
    Real kx = 0;            // N*m per m
    Real kv = 0;            // N*m per m/s
    Real ktheta = 0;        // N*m per rad
    Real komega = 0;        // N*m per rad/s
    Real torque_limit = 0;  // N*m, output clamp; <= 0 = unlimited
};

// Stationary regulation at the origin: tau = -K * [x, v, theta, omega].
// Gains are designed offline for a fixed sample period; dt is unused.
class Lqr {
public:
    Lqr() = default;
    explicit Lqr(const LqrGains& gains) : gains_(gains) {
    }

    void reset() {
    }

    Real step(const Measurement& m, Real /* dt */) const {
        const Real tau = -(gains_.kx * m.wheel_position
                         + gains_.kv * m.wheel_velocity
                         + gains_.ktheta * m.theta
                         + gains_.komega * m.theta_dot);
        return clamp_symmetric(tau, gains_.torque_limit);
    }

private:
    LqrGains gains_{};
};

}  // namespace ctrl
}  // namespace minirobi
