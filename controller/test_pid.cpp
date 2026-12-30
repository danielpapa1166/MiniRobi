#include <cmath>
#include <cstdio>

#include "pid.hpp"

using namespace minirobi::ctrl;

namespace {

int failures = 0;

void expect_near(const char* name, Real actual, Real expected) {
    if (std::fabs(actual - expected) > 1e-6f) {
        std::printf("FAIL %s: got %g, expected %g\n", name, actual, expected);
        ++failures;
    }
}

Measurement lean(Real theta, Real theta_dot = 0) {
    return {theta, theta_dot, 0, 0};
}

}  // namespace

int main() {
    PidGains gains;
    gains.kp = 2;
    gains.kd = 0.5f;
    AnglePid pid(gains);
    expect_near("proportional", pid.step(lean(0.1f), 0.005f), 0.2f);
    expect_near("derivative", pid.step(lean(0, 1), 0.005f), 0.5f);

    pid.set_setpoint(0.1f);
    expect_near("setpoint", pid.step(lean(0.1f), 0.005f), 0);

    PidGains integral_only;
    integral_only.ki = 1;
    AnglePid integrating(integral_only);
    integrating.step(lean(0.1f), 0.1f);
    expect_near("integral", integrating.step(lean(0.1f), 0.1f), 0.02f);
    integrating.reset();
    expect_near("reset", integrating.step(lean(0), 0.1f), 0);

    PidGains limited;
    limited.kp = 100;
    limited.ki = 10;
    limited.torque_limit = 0.3f;
    AnglePid saturating(limited);
    expect_near("clamp +", saturating.step(lean(1), 0.01f), 0.3f);
    expect_near("clamp -", saturating.step(lean(-1), 0.01f), -0.3f);

    // Long saturation must not wind up the integrator.
    AnglePid windup(limited);
    for (int i = 0; i < 1000; ++i) {
        windup.step(lean(1), 0.01f);
    }
    expect_near("no windup", windup.step(lean(0), 0.01f), 0);

    if (failures == 0) {
        std::printf("all pid tests passed\n");
    }
    return failures;
}
