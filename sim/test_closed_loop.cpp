// Usage: test_closed_loop <config.cfg> [--controller 0..3] [--opposite-lean]
//        [--scenario stationary|forward|reverse|reversal|pushes]
// The controller from the config must keep the robot upright from the initial
// lean, recover from the push and, for the cascade, stop the drift and track
// the velocity step. Stationary LQR returns to the origin; moving-reference
// scenarios must stop at their final target.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "simulation.hpp"

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: %s <config.cfg> [--controller 0..3] "
                    "[--opposite-lean] [--scenario "
                    "stationary|forward|reverse|reversal|pushes]\n", argv[0]);
        return 2;
    }
    auto cfg = minirobi::read_config(argv[1]);
    bool opposite_lean = false;
    std::string scenario = "stationary";
    for (int i = 2; i < argc; ++i) {
        const std::string option = argv[i];
        if (option == "--controller" && i + 1 < argc) {
            const std::string mode = argv[++i];
            if (mode.size() != 1 || mode[0] < '0' || mode[0] > '3') {
                std::printf("controller must be 0, 1, 2 or 3\n");
                return 2;
            }
            cfg["controller"] = mode[0] - '0';
        } else if (option == "--opposite-lean") {
            opposite_lean = true;
        } else if (option == "--scenario" && i + 1 < argc) {
            scenario = argv[++i];
        } else {
            std::printf("unknown or incomplete option: %s\n", argv[i]);
            return 2;
        }
    }
    const bool tracking = scenario != "stationary";
    if (tracking) {
        if (scenario != "forward" && scenario != "reverse" &&
            scenario != "reversal" && scenario != "pushes") {
            std::printf("unknown scenario: %s\n", scenario.c_str());
            return 2;
        }
        cfg["controller"] = 3;
        cfg["velocity_ref"] = scenario == "reverse" ? -0.3 : 0.3;
        cfg["velocity_ref_time"] = 2;
        cfg["velocity_ref_stop_time"] = 6;
        cfg["t_end"] = 12;
        if (scenario == "reversal") {
            cfg["velocity_ref_2"] = -0.3;
            cfg["velocity_ref_time_2"] = 6;
            cfg["velocity_ref_stop_time"] = 12;
            cfg["t_end"] = 18;
        } else if (scenario == "pushes") {
            cfg["push_theta_dot_2"] = 0.5;
            cfg["push_time_2"] = 4;
            cfg["push_theta_dot_3"] = 0.5;
            cfg["push_time_3"] = 9;
        }
    } else if (minirobi::get(cfg, "controller") == 3) {
        cfg["velocity_ref"] = 0;
    }
    if (opposite_lean) {
        cfg["theta0"] = -minirobi::get(cfg, "theta0");
        cfg["push_theta_dot"] = -minirobi::get(cfg, "push_theta_dot");
    }
    const auto setup = minirobi::load_setup(cfg);
    if (setup.controller == minirobi::ControllerMode::None) {
        std::printf("FAIL no controller selected in the config\n");
        return 2;
    }
    std::printf("controller %d: theta0 %g rad, push %g rad/s at %g s, "
                "duration %g s, velocity reference %g m/s\n",
                static_cast<int>(setup.controller), setup.theta0,
                setup.push_theta_dot, setup.push_time, setup.t_end,
                setup.velocity_ref);

    double max_lean = 0.0;
    double max_tau = 0.0;
    double max_position = 0.0;
    double velocity_before_step = 0.0;
    double last_time = -1.0;
    double plateau_error = 0;
    int plateau_samples = 0;
    bool reference_timing = true;
    bool slew_ok = true;
    bool commands_ok = true;
    minirobi::ReferenceLog previous_ref;
    minirobi::ReferenceLog final_ref;
    bool finite = true;
    minirobi::State last{};
    const bool fell = minirobi::simulate(
        setup, [&](double t, const minirobi::State& s, double tau,
                   const minirobi::ReferenceLog& ref) {
            finite = finite && std::isfinite(t) && std::isfinite(tau) &&
                std::isfinite(ref.v_cmd) && std::isfinite(ref.v_ref) &&
                std::isfinite(ref.x_ref) &&
                std::all_of(s.begin(), s.end(), [](double value) {
                    return std::isfinite(value);
                });
            max_lean = std::max(max_lean, std::abs(s[2]));
            max_tau = std::max(max_tau, std::abs(tau));
            max_position = std::max(max_position, std::abs(s[0]));
            if (t < setup.velocity_ref_time) {
                velocity_before_step = s[1];
            }
            if (tracking) {
                double expected_command = 0;
                if (t >= 2 && t < 6) {
                    expected_command = scenario == "reverse" ? -0.3 : 0.3;
                } else if (scenario == "reversal" && t >= 6 && t < 12) {
                    expected_command = -0.3;
                }
                commands_ok = commands_ok &&
                    std::abs(ref.v_cmd - expected_command) < 1e-8;
                const double plateau_start = scenario == "pushes" ? 5.5 : 4.5;
                if ((t >= plateau_start && t <= 5.9) ||
                    (scenario == "reversal" && t >= 10.5 && t <= 11.9)) {
                    commands_ok = commands_ok &&
                        std::abs(ref.v_ref - expected_command) < 1e-6;
                    plateau_error = std::max(
                        plateau_error, std::abs(s[1] - ref.v_ref));
                    ++plateau_samples;
                }
                if (last_time >= 0) {
                    // This nominal trajectory must leave the guard inactive.
                    const double integrated = previous_ref.x_ref +
                        previous_ref.v_ref * setup.control_dt;
                    reference_timing = reference_timing &&
                        std::abs(ref.x_ref - integrated) < 2e-7;
                    slew_ok = slew_ok &&
                        std::abs(ref.v_ref - previous_ref.v_ref) <=
                            setup.reference_limits.max_accel *
                                setup.control_dt + 1e-6;
                }
                slew_ok = slew_ok && std::abs(ref.v_ref) <=
                    setup.reference_limits.max_speed + 1e-6;
                previous_ref = ref;
            }
            final_ref = ref;
            last_time = t;
            last = s;
        });

    int failures = 0;
    if (!finite) {
        std::printf("FAIL nonfinite state, torque or time in the log\n");
        ++failures;
    }
    if (std::abs(last_time - setup.t_end) > setup.control_dt / 2 + 1e-12) {
        std::printf("FAIL incomplete run: last time %g s, expected %g s\n",
                    last_time, setup.t_end);
        ++failures;
    }
    if (fell || max_lean > 0.3) {
        std::printf("FAIL fell or leaned too far (max %g rad)\n", max_lean);
        ++failures;
    }
    if (std::abs(last[2]) >= 1e-3 || std::abs(last[3]) >= 1e-2) {
        std::printf("FAIL not settled: theta %g, theta_dot %g\n", last[2],
                    last[3]);
        ++failures;
    }
    const double limit = setup.controller == minirobi::ControllerMode::Lqr
        ? setup.lqr_gains.torque_limit : setup.gains.torque_limit;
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
    if (setup.controller == minirobi::ControllerMode::Lqr) {
        if (std::abs(last[0] - final_ref.x_ref) >= 0.01 ||
            std::abs(last[1]) >= 0.01) {
            std::printf("FAIL position not regulated: x %g m, ref %g m, "
                        "v %g m/s\n", last[0], final_ref.x_ref, last[1]);
            ++failures;
        }
        if (!tracking && max_position >= 0.1) {
            std::printf("FAIL displacement too large: %g m\n", max_position);
            ++failures;
        }
    }
    if (tracking) {
        if (!reference_timing || !slew_ok || !commands_ok ||
            final_ref.v_ref != 0) {
            std::printf("FAIL reference integration, slew or final stop\n");
            ++failures;
        }
        if (plateau_samples == 0 || plateau_error > 0.03) {
            std::printf("FAIL plateau error %g m/s (%d samples)\n",
                        plateau_error, plateau_samples);
            ++failures;
        }
        if (scenario != "reversal") {
            const double expected = scenario == "reverse" ? -1.2 : 1.2;
            if (std::abs(final_ref.x_ref - expected) > 0.001) {
                std::printf("FAIL reference %g m, expected %g m\n",
                            final_ref.x_ref, expected);
                ++failures;
            }
        } else if (std::abs(final_ref.x_ref + 0.42) > 0.001) {
            std::printf("FAIL reversal reference %g m, expected -0.42 m\n",
                        final_ref.x_ref);
            ++failures;
        }
        std::printf("%s: final reference %.9g m, plateau error %.9g m/s\n",
                    scenario.c_str(), final_ref.x_ref, plateau_error);
    }
    if (failures == 0) {
        std::printf("closed loop ok: max lean %g rad, max torque %g N*m, "
                    "max displacement %g m\n",
                    max_lean, max_tau, max_position);
        std::printf("final: x %.9g m, v %.9g m/s, theta %.9g rad, "
                    "theta_dot %.9g rad/s\n",
                    last[0], last[1], last[2], last[3]);
    }
    return failures;
}
