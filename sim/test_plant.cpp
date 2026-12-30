#include <cmath>
#include <cstdio>

#include "plant.hpp"

using namespace minirobi;

int main() {
    const Params p;
    int failures = 0;

    // Free motion (tau = 0) conserves energy.
    State s{0.0, 0.0, 0.3, 0.0};
    const double e0 = energy(p, s);
    for (int i = 0; i < 400; ++i) {
        s = rk4_step(p, s, 0.0, 0.001);
    }
    const double drift = std::abs(energy(p, s) - e0) / std::abs(e0);
    if (drift > 1e-7) {
        std::printf("FAIL energy drift %g\n", drift);
        ++failures;
    }

    // The upright equilibrium is unstable: a small lean grows.
    s = {0.0, 0.0, 0.01, 0.0};
    for (int i = 0; i < 200; ++i) {
        s = rk4_step(p, s, 0.0, 0.001);
    }
    if (!(s[2] > 0.01)) {
        std::printf("FAIL lean did not grow: %g\n", s[2]);
        ++failures;
    }

    // Accelerating the wheels forward pitches the body backward.
    s = {};
    for (int i = 0; i < 10; ++i) {
        s = rk4_step(p, s, 0.05, 0.001);
    }
    if (!(s[1] > 0.0 && s[3] < 0.0)) {
        std::printf("FAIL torque sign\n");
        ++failures;
    }

    // Perfectly upright, at rest, no torque: stays put.
    s = {};
    for (int i = 0; i < 100; ++i) {
        s = rk4_step(p, s, 0.0, 0.001);
    }
    if (s[0] != 0.0 || s[2] != 0.0) {
        std::printf("FAIL equilibrium\n");
        ++failures;
    }

    if (failures == 0) {
        std::printf("all plant tests passed\n");
    }
    return failures;
}
