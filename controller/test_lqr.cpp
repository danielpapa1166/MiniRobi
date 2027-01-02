#include <cmath>
#include <cstdio>

#include "lqr.hpp"

using namespace minirobi::ctrl;

namespace {

int failures = 0;

void expect_near(const char* name, Real actual, Real expected) {
    if (!std::isfinite(actual) || std::fabs(actual - expected) > 1e-6f) {
        std::printf("FAIL %s: got %g, expected %g\n", name, actual, expected);
        ++failures;
    }
}

}  // namespace

int main() {
    LqrGains gains;
    gains.kx = 2;
    gains.kv = 3;
    gains.ktheta = 5;
    gains.komega = 7;
    const Lqr lqr(gains);
    const Real dt = 0.005f;
    expect_near("zero state", lqr.step(Measurement{}, dt), 0);

    // Isolate named fields: Measurement order differs from state-vector order.
    Measurement position{};
    position.wheel_position = 0.25f;
    expect_near("position feedback", lqr.step(position, dt), -0.5f);

    Measurement velocity{};
    velocity.wheel_velocity = -0.5f;
    expect_near("velocity feedback", lqr.step(velocity, dt), 1.5f);

    Measurement pitch{};
    pitch.theta = 0.125f;
    expect_near("pitch feedback", lqr.step(pitch, dt), -0.625f);

    Measurement rate{};
    rate.theta_dot = -0.25f;
    expect_near("pitch-rate feedback", lqr.step(rate, dt), 1.75f);

    Measurement combined{};
    combined.wheel_position = 0.25f;
    combined.wheel_velocity = -0.5f;
    combined.theta = 0.125f;
    combined.theta_dot = -0.25f;
    expect_near("combined feedback", lqr.step(combined, dt), 2.125f);
    expect_near("default gains", Lqr{}.step(combined, dt), 0);

    LqrGains nominal;
    nominal.ktheta = -0.82006825f;
    const Lqr balance(nominal);
    Measurement lean{};
    lean.theta = 0.1f;
    expect_near("forward lean drives forward", balance.step(lean, dt),
                0.082006825f);
    lean.theta = -0.1f;
    expect_near("backward lean drives backward", balance.step(lean, dt),
                -0.082006825f);

    LqrGains limited;
    limited.ktheta = -2;
    limited.torque_limit = 0.3f;
    Lqr saturating(limited);
    lean.theta = 1;
    expect_near("clamp +", saturating.step(lean, dt), 0.3f);
    lean.theta = -1;
    expect_near("clamp -", saturating.step(lean, dt), -0.3f);
    lean.theta = 0.05f;
    expect_near("within limit +", saturating.step(lean, dt), 0.1f);
    lean.theta = -0.05f;
    expect_near("within limit -", saturating.step(lean, dt), -0.1f);

    limited.torque_limit = 0;
    const Lqr unlimited(limited);
    lean.theta = 1;
    expect_near("zero limit +", unlimited.step(lean, dt), 2);
    lean.theta = -1;
    expect_near("zero limit -", unlimited.step(lean, dt), -2);
    limited.torque_limit = -0.3f;
    const Lqr negative_limit(limited);
    expect_near("negative limit", negative_limit.step(lean, dt), -2);

    expect_near("dt independent", lqr.step(combined, 0.1f), 2.125f);
    Lqr resettable(gains);
    expect_near("before reset", resettable.step(combined, dt), 2.125f);
    resettable.step(position, dt);
    resettable.reset();
    expect_near("after reset", resettable.step(combined, dt), 2.125f);
    expect_near("no history", resettable.step(Measurement{}, dt), 0);

    const LongitudinalReference target{1.25f, -0.5f};
    Measurement tracking{};
    tracking.wheel_position = target.position;
    tracking.wheel_velocity = target.velocity;
    expect_near("zero tracking error", lqr.step(tracking, dt, target), 0);
    tracking.wheel_position += 0.25f;
    expect_near("reference position", lqr.step(tracking, dt, target), -0.5f);
    tracking.wheel_position = target.position;
    tracking.wheel_velocity -= 0.5f;
    expect_near("reference velocity", lqr.step(tracking, dt, target), 1.5f);
    tracking.theta = 0.125f;
    tracking.theta_dot = -0.25f;
    expect_near("tracking named fields", lqr.step(tracking, dt, target),
                2.625f);
    expect_near("tracking dt independent", lqr.step(tracking, 0.1f, target),
                2.625f);
    LqrGains tracking_limit = gains;
    tracking_limit.torque_limit = 0.2f;
    const Lqr limited_tracking(tracking_limit);
    expect_near("tracking clamp +",
                limited_tracking.step(tracking, dt, target), 0.2f);
    tracking.wheel_position = target.position + 10;
    expect_near("tracking clamp -",
                limited_tracking.step(tracking, dt, target), -0.2f);

    if (failures == 0) {
        std::printf("all lqr tests passed\n");
    }
    return failures;
}
