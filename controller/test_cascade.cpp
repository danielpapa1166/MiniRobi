#include <cmath>
#include <cstdio>

#include "cascade.hpp"

using namespace minirobi::ctrl;

namespace {

int failures = 0;

void expect_near(const char* name, Real actual, Real expected) {
    if (std::fabs(actual - expected) > 1e-6f) {
        std::printf("FAIL %s: got %g, expected %g\n", name, actual, expected);
        ++failures;
    }
}

Measurement moving(Real velocity, Real theta = 0) {
    return {theta, 0, velocity, 0};
}

}  // namespace

int main() {
    VelocityGains gains;
    gains.kp = 0.5f;
    VelocityPi outer(gains);
    outer.set_setpoint(0.2f);
    expect_near("lean forward to speed up", outer.step(moving(0), 0.01f), 0.1f);
    expect_near("lean back to slow down", outer.step(moving(0.4f), 0.01f),
                -0.1f);

    VelocityGains integral_only;
    integral_only.ki = 1;
    VelocityPi integrating(integral_only);
    integrating.set_setpoint(0.1f);
    integrating.step(moving(0), 0.1f);
    expect_near("integral", integrating.step(moving(0), 0.1f), 0.02f);
    integrating.reset();
    expect_near("reset", integrating.step(moving(0.1f), 0.1f), 0);

    VelocityGains limited;
    limited.kp = 10;
    limited.ki = 10;
    limited.angle_limit = 0.2f;
    VelocityPi saturating(limited);
    saturating.set_setpoint(1);
    expect_near("angle clamp", saturating.step(moving(0), 0.01f), 0.2f);
    for (int i = 0; i < 1000; ++i) {
        saturating.step(moving(0), 0.01f);
    }
    saturating.set_setpoint(0);
    expect_near("no windup", saturating.step(moving(0), 0.01f), 0);

    // Cascade: speeding up means a lean setpoint ahead of the current lean,
    // which the angle loop answers with a negative (backward) wheel torque
    // that tips the body forward.
    PidGains angle;
    angle.kp = 2;
    VelocityGains outer_gains;
    outer_gains.kp = 0.5f;
    Cascade cascade(angle, outer_gains);
    cascade.set_velocity_setpoint(0.2f);
    expect_near("cascade", cascade.step(moving(0), 0.01f), -0.2f);

    if (failures == 0) {
        std::printf("all cascade tests passed\n");
    }
    return failures;
}
