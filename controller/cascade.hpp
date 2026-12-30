#pragma once

#include "pid.hpp"
#include "velocity_pi.hpp"

namespace minirobi {
namespace ctrl {

// Cascade: velocity loop (outer) sets the lean setpoint of the angle loop
// (inner). Same call convention as the other controllers.
class Cascade {
public:
    Cascade() = default;
    Cascade(const PidGains& angle, const VelocityGains& velocity)
        : angle_(angle), velocity_(velocity) {}

    void reset() {
        angle_.reset();
        velocity_.reset();
    }
    void set_velocity_setpoint(Real velocity_ref) {
        velocity_.set_setpoint(velocity_ref);
    }

    Real step(const Measurement& m, Real dt) {
        angle_.set_setpoint(velocity_.step(m, dt));
        return angle_.step(m, dt);
    }

private:
    AnglePid angle_;
    VelocityPi velocity_;
};

}  // namespace ctrl
}  // namespace minirobi
