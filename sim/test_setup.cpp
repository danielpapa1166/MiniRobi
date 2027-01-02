// Usage: test_setup <config.cfg>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

#include "simulation.hpp"

using namespace minirobi;

namespace {

int failures = 0;

void expect(bool condition, const char* name) {
    if (!condition) {
        std::printf("FAIL %s\n", name);
        ++failures;
    }
}

void expect_error(const Config& cfg, const char* message) {
    try {
        load_setup(cfg);
        std::printf("FAIL expected error containing: %s\n", message);
        ++failures;
    } catch (const std::runtime_error& error) {
        expect(std::string(error.what()).find(message) != std::string::npos,
               error.what());
    }
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::printf("usage: %s <config.cfg>\n", argv[0]);
        return 2;
    }
    auto cfg = read_config(argv[1]);
    cfg["controller"] = 3;
    cfg["velocity_ref"] = 0;
    const auto setup = load_setup(cfg);
    expect(setup.controller == ControllerMode::Lqr, "LQR selected");
    expect(setup.plant.wheel_radius == get(cfg, "wheel_radius"),
           "plant parameters loaded from config");
    expect(setup.lqr_gains.kx == static_cast<ctrl::Real>(get(cfg, "lqr_kx")),
           "position gain loaded");
    expect(setup.lqr_gains.kv == static_cast<ctrl::Real>(get(cfg, "lqr_kv")),
           "velocity gain loaded");
    expect(setup.lqr_gains.ktheta ==
               static_cast<ctrl::Real>(get(cfg, "lqr_ktheta")),
           "pitch gain loaded");
    expect(setup.lqr_gains.komega ==
               static_cast<ctrl::Real>(get(cfg, "lqr_komega")),
           "pitch-rate gain loaded");
    expect(setup.lqr_gains.torque_limit == setup.gains.torque_limit,
           "shared torque limit");

    const char* keys[] = {"lqr_kx", "lqr_kv", "lqr_ktheta", "lqr_komega"};
    const double invalid[] = {
        std::numeric_limits<double>::quiet_NaN(),
        std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        std::numeric_limits<double>::max(),
        -std::numeric_limits<double>::max(),
    };
    for (const char* key : keys) {
        auto missing = cfg;
        missing.erase(key);
        expect_error(missing, key);
        for (double value : invalid) {
            auto bad = cfg;
            bad[key] = value;
            expect_error(bad, key);
        }
    }
    for (double value : invalid) {
        auto bad = cfg;
        bad["torque_limit"] = value;
        expect_error(bad, "torque_limit");
    }
    for (double velocity : {-0.2, 0.2}) {
        auto moving = cfg;
        moving["velocity_ref"] = velocity;
        expect(load_setup(moving).velocity_ref == velocity,
               "LQR accepts moving references");
    }
    for (const char* key : {"lqr_max_speed", "lqr_max_accel",
                            "lqr_max_position_lead"}) {
        for (double value : {0.0, -0.1, 1e-100}) {
            auto bad = cfg;
            bad[key] = value;
            expect_error(bad, key);
        }
        for (double value : invalid) {
            auto bad = cfg;
            bad[key] = value;
            expect_error(bad, key);
        }
    }
    for (const char* key : {"velocity_ref", "velocity_ref_time",
                            "velocity_ref_stop_time"}) {
        for (double value : invalid) {
            if (std::isfinite(value) && std::string(key) != "velocity_ref") {
                continue;
            }
            auto bad = cfg;
            bad[key] = value;
            expect_error(bad, key);
        }
    }
    for (double rate : {0.0, -1.0, 1e-300, 1e300}) {
        auto bad = cfg;
        bad["control_rate_hz"] = rate;
        expect_error(bad, "control_rate_hz");
    }

    // Neither cost weights nor generated gains are required by older modes.
    auto legacy = cfg;
    for (auto it = legacy.begin(); it != legacy.end();) {
        if (it->first.compare(0, 4, "lqr_") == 0) {
            it = legacy.erase(it);
        } else {
            ++it;
        }
    }
    legacy["velocity_ref"] = 0.2;
    for (int mode = 0; mode <= 2; ++mode) {
        legacy["controller"] = mode;
        expect(static_cast<int>(load_setup(legacy).controller) == mode,
               "legacy config without LQR keys loads");
    }
    legacy["controller"] = 3;
    legacy["velocity_ref"] = 0;
    for (const char* key : keys) {
        legacy[key] = get(cfg, key);
    }
    expect(load_setup(legacy).controller == ControllerMode::Lqr,
           "LQR runtime needs no cost weights");
    expect(load_setup(legacy).reference_limits.max_speed == 0.4f,
           "old LQR config gets reference defaults");
    for (const char* key : keys) {
        legacy[key] = invalid[0];
    }
    for (int mode = 0; mode <= 2; ++mode) {
        legacy["controller"] = mode;
        expect(static_cast<int>(load_setup(legacy).controller) == mode,
               "legacy modes ignore unused invalid LQR gains");
    }

    // Exercise dispatch, sensor mapping and push timing in the shared loop.
    auto dispatch = cfg;
    dispatch["lqr_kx"] = 0;
    dispatch["lqr_kv"] = 0;
    dispatch["lqr_ktheta"] = -0.5;
    dispatch["lqr_komega"] = -0.25;
    dispatch["theta0"] = 0.1;
    dispatch["push_time"] = 0;
    dispatch["push_theta_dot"] = 0.3;
    dispatch["t_end"] = 2 * setup.control_dt;
    for (double limit : {0.2, 0.1}) {
        dispatch["torque_limit"] = limit;
        const auto short_run = load_setup(dispatch);
        int samples = 0;
        const bool fell = simulate(
            short_run, [&](double t, const State& s, double tau) {
                expect(std::abs(t - samples * setup.control_dt) < 1e-12,
                       "configured control period");
                if (samples == 0) {
                    expect(s[2] == 0.1 && s[3] == 0.3,
                           "initial lean and push reach measurement");
                    const double expected = limit > 0.125 ? 0.125 : 0.1;
                    expect(std::abs(tau - expected) < 1e-6,
                           "LQR dispatch applies feedback and torque clamp");
                }
                ++samples;
            });
        expect(!fell && samples == 3, "short simulation completes");
    }

    auto schedule = cfg;
    schedule["theta0"] = 0;
    schedule["push_theta_dot"] = 0;
    schedule["velocity_ref"] = 0.3;
    schedule["velocity_ref_time"] = 0.003;
    schedule["velocity_ref_stop_time"] = 0.009;
    schedule["t_end"] = 0.015;
    const auto scheduled = load_setup(schedule);
    int rows = 0;
    simulate(scheduled, [&](double, const State&, double,
                            const ReferenceLog& ref) {
        if (rows == 0) {
            expect(ref.v_cmd == 0 && ref.v_ref == 0 && ref.x_ref == 0,
                   "command not applied early");
        } else if (rows == 1) {
            expect(ref.v_cmd == 0.3 && std::abs(ref.v_ref - 0.0025) < 1e-8 &&
                       ref.x_ref == 0, "slew before control, integrate after");
        } else {
            expect(ref.v_cmd == 0 && ref.v_ref == 0 &&
                       std::abs(ref.x_ref - 0.0000125) < 1e-10,
                   "stop preserves exactly one integrated interval");
        }
        ++rows;
    });
    expect(rows == 4, "scheduled log covers all control ticks");

    schedule["velocity_ref_2"] = -0.3;
    expect_error(schedule, "velocity_ref_time_2");
    schedule["velocity_ref_time_2"] = 0.007;
    schedule["push_time_2"] = 0.012;
    expect_error(schedule, "push_theta_dot_2");
    schedule["push_theta_dot_2"] = 0.2;
    expect(load_setup(schedule).velocity_changes.size() == 1 &&
               load_setup(schedule).pushes.size() == 1,
           "extra command and push loaded");
    schedule["velocity_ref_2"] = std::numeric_limits<double>::quiet_NaN();
    expect_error(schedule, "velocity_ref_2");

    if (failures == 0) {
        std::printf("all setup tests passed\n");
    }
    return failures;
}
