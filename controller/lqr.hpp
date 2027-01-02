#pragma once

#include "longitudinal_reference.hpp"

namespace minirobi {
namespace ctrl {

struct LqrGains {
    Real kx = 0;            // N*m per m
    Real kv = 0;            // N*m per m/s
    Real ktheta = 0;        // N*m per rad
    Real komega = 0;        // N*m per rad/s
    Real torque_limit = 0;  // N*m, output clamp; <= 0 = unlimited
};

// Tracking: tau = -K * [x - x_ref, v - v_ref, theta, omega].
// Gains are designed offline for a fixed sample period; dt is unused.
class Lqr {
public:
    Lqr() = default;
    explicit Lqr(const LqrGains& gains) : gains_(gains) {
    }

    void reset() {
    }

    Real step(const Measurement& m, Real dt) const {
        return step(m, dt, LongitudinalReference{});
    }

    Real step(const Measurement& m, Real /* dt */,
              const LongitudinalReference& reference) const {
        const Real tau = -(gains_.kx *
                             (m.wheel_position - reference.position)
                         + gains_.kv *
                             (m.wheel_velocity - reference.velocity)
                         + gains_.ktheta * m.theta
                         + gains_.komega * m.theta_dot);
        return clamp_symmetric(tau, gains_.torque_limit);
    }

private:
    LqrGains gains_{};
};

}  // namespace ctrl
}  // namespace minirobi
