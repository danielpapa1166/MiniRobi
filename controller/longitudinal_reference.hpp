#pragma once

#include <algorithm>
#include <cmath>

#include "types.hpp"

namespace minirobi {
namespace ctrl {

struct LongitudinalReference {
    Real position = 0;
    Real velocity = 0;
};

struct ReferenceLimits {
    Real max_speed = 0.4f;
    Real max_accel = 0.5f;
    Real max_position_lead = 0.25f;
};

// Call update_velocity(), use its snapshot for control/logging, then advance()
// exactly once per control period. Limits and dt must be finite and positive.
class LongitudinalReferenceGenerator {
public:
    LongitudinalReferenceGenerator() = default;
    explicit LongitudinalReferenceGenerator(const ReferenceLimits& limits)
        : limits_(limits) {
    }

    void reset(Real measured_position = 0) {
        reference_ = {measured_position, 0};
        command_ = 0;
    }

    // Invalid commands leave the previous command intact; no exceptions/I/O.
    bool set_velocity_command(Real command) {
        if (!std::isfinite(command)) {
            return false;
        }
        command_ = command;
        return true;
    }

    Real velocity_command() const {
        return command_;
    }

    LongitudinalReference state() const {
        return reference_;
    }

    LongitudinalReference update_velocity(Real dt) {
        const Real target = clamp_symmetric(command_, limits_.max_speed);
        const Real change = clamp_symmetric(
            target - reference_.velocity, limits_.max_accel * dt);
        reference_.velocity += change;
        return reference_;
    }

    void advance(Real measured_position, Real dt) {
        Real dx = reference_.velocity * dt;
        const Real lead = reference_.position - measured_position;
        if (dx > 0) {
            dx = std::min(dx, std::max(
                Real{0}, limits_.max_position_lead - lead));
        } else if (dx < 0) {
            dx = std::max(dx, std::min(
                Real{0}, -limits_.max_position_lead - lead));
        }
        reference_.position += dx;
    }

private:
    ReferenceLimits limits_{};
    LongitudinalReference reference_{};
    Real command_ = 0;
};

}  // namespace ctrl
}  // namespace minirobi
