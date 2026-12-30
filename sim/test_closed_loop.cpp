// Usage: test_closed_loop <config.cfg>
// The controller from the config must keep the robot upright from the initial
// lean, recover from the push and, for the cascade, stop the drift and track
// the velocity step.

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "simulation.hpp"

int main(int argc, char** argv) {
    if (argc != 2) {
        std::printf("usage: %s <config.cfg>\n", argv[0]);
        return 2;
    }
    const auto setup = minirobi::load_setup(minirobi::read_config(argv[1]));
    if (setup.controller == minirobi::ControllerMode::None) {
        std::printf("FAIL no controller selected in the config\n");
        return 2;
    }

    double max_lean = 0.0;
    double max_tau = 0.0;
    double velocity_before_step = 0.0;
    minirobi::State last{};
    const bool fell = minirobi::simulate(
        setup, [&](double t, const minirobi::State& s, double tau) {
            max_lean = std::max(max_lean, std::abs(s[2]));
            max_tau = std::max(max_tau, std::abs(tau));
            if (t < setup.velocity_ref_time) {
                velocity_before_step = s[1];
            }
            last = s;
        });

    int failures = 0;
    if (fell || max_lean > 0.3) {
        std::printf("FAIL fell or leaned too far (max %g rad)\n", max_lean);
        ++failures;
    }
    if (std::abs(last[2]) > 1e-3 || std::abs(last[3]) > 1e-2) {
        std::printf("FAIL not settled: theta %g, theta_dot %g\n", last[2],
                    last[3]);
        ++failures;
    }
    const double limit = setup.gains.torque_limit;
    if (limit > 0.0 && max_tau > limit * 1.0001) {
        std::printf("FAIL torque %g above limit %g\n", max_tau, limit);
        ++failures;
    }
    if (setup.controller == minirobi::ControllerMode::Cascade) {
        if (std::abs(velocity_before_step) > 0.01) {
            std::printf("FAIL still drifting before the step: %g m/s\n",
                        velocity_before_step);
            ++failures;
        }
        if (std::abs(last[1] - setup.velocity_ref) > 0.01) {
            std::printf("FAIL velocity %g m/s, setpoint %g m/s\n", last[1],
                        setup.velocity_ref);
            ++failures;
        }
    }
    if (failures == 0) {
        std::printf("closed loop ok: max lean %g rad, max torque %g N*m\n",
                    max_lean, max_tau);
    }
    return failures;
}
