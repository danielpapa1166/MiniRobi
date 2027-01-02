#include <cmath>
#include <cstdio>
#include <limits>

#include "longitudinal_reference.hpp"

using namespace minirobi::ctrl;

namespace {

int failures = 0;

void expect(bool condition, const char* name) {
    if (!condition) {
        std::printf("FAIL %s\n", name);
        ++failures;
    }
}

void near(Real actual, Real expected, const char* name) {
    expect(std::isfinite(actual) && std::abs(actual - expected) < 2e-6f,
           name);
}

}  // namespace

int main() {
    ReferenceLimits limits;
    limits.max_speed = 0.2f;
    limits.max_accel = 0.5f;
    limits.max_position_lead = 0.25f;
    LongitudinalReferenceGenerator reference(limits);
    const Real dt = 0.1f;

    reference.reset(1.5f);
    for (int i = 0; i < 10; ++i) {
        const auto used = reference.update_velocity(dt);
        near(used.position, 1.5f, "zero command holds reset position");
        near(used.velocity, 0, "zero command holds velocity");
        reference.advance(-1, dt);
    }
    near(reference.state().position, 1.5f, "push does not re-anchor target");

    for (const Real sign : {Real{1}, Real{-1}}) {
        reference.reset();
        expect(reference.set_velocity_command(sign), "finite command accepted");
        Real integral = 0;
        Real previous_velocity = 0;
        for (int i = 0; i < 20; ++i) {
            const auto used = reference.update_velocity(dt);
            near(used.position, integral, "snapshot precedes integration");
            expect(std::abs(used.velocity - previous_velocity) <=
                       limits.max_accel * dt + 1e-6f, "slew limit");
            expect(std::abs(used.velocity) <= limits.max_speed + 1e-6f,
                   "symmetric speed limit");
            integral += used.velocity * dt;
            reference.advance(used.position, dt);
            near(reference.state().position, integral, "one discrete integral");
            previous_velocity = used.velocity;
        }
        near(reference.state().velocity, sign * limits.max_speed,
             "command clamped at speed limit");
        reference.set_velocity_command(0);
        for (int i = 0; i < 10; ++i) {
            const auto used = reference.update_velocity(dt);
            expect(std::abs(used.velocity - previous_velocity) <=
                       limits.max_accel * dt + 1e-6f, "deceleration limit");
            near(used.position, integral, "stop does not reset position");
            integral += used.velocity * dt;
            reference.advance(used.position, dt);
            previous_velocity = used.velocity;
        }
        near(reference.state().velocity, 0, "stop reaches exact zero");
        const Real stopped = reference.state().position;
        for (int i = 0; i < 20; ++i) {
            reference.update_velocity(dt);
            reference.advance(stopped + sign, dt);
        }
        near(reference.state().position, stopped,
             "stopped target survives push");

        reference.reset();
        reference.set_velocity_command(sign);
        for (int i = 0; i < 100; ++i) {
            reference.update_velocity(dt);
            reference.advance(0, dt);
            expect(sign * reference.state().position <=
                       limits.max_position_lead + 1e-6f, "blocked lead guard");
        }
        near(reference.state().position, sign * limits.max_position_lead,
             "blocked reference reaches guard");
        reference.set_velocity_command(-sign);
        for (int i = 0; i < 10; ++i) {
            reference.update_velocity(dt);
            reference.advance(0, dt);
        }
        expect(sign * reference.state().position < limits.max_position_lead,
               "reversal unwinds blocked lead");
    }

    reference.reset(2);
    reference.set_velocity_command(0.2f);
    reference.update_velocity(dt);
    reference.advance(-10, dt);
    near(reference.state().position, 2,
         "external excess lead is not re-anchored");
    reference.set_velocity_command(-0.2f);
    for (int i = 0; i < 4; ++i) {
        reference.update_velocity(dt);
        reference.advance(-10, dt);
    }
    expect(reference.state().position < 2, "unwind even beyond lead guard");

    reference.set_velocity_command(0.1f);
    for (const Real invalid : {std::numeric_limits<Real>::quiet_NaN(),
                               std::numeric_limits<Real>::infinity()}) {
        expect(!reference.set_velocity_command(invalid), "reject bad command");
        near(reference.velocity_command(), 0.1f, "bad command leaves previous");
    }
    reference.reset(-2);
    near(reference.velocity_command(), 0, "reset clears command");
    near(reference.state().velocity, 0, "reset clears velocity");
    near(reference.state().position, -2, "explicit re-enable initialization");

    if (failures == 0) {
        std::printf("all longitudinal reference tests passed\n");
    }
    return failures;
}
