#pragma once

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include "cascade.hpp"
#include "config.hpp"
#include "lqr.hpp"
#include "pid.hpp"
#include "plant.hpp"

namespace minirobi {

enum class ControllerMode { None = 0, AnglePid = 1, Cascade = 2, Lqr = 3 };

struct Setup {
    Params plant;
    ctrl::PidGains gains;
    ctrl::VelocityGains velocity_gains;
    ctrl::LqrGains lqr_gains;
    ControllerMode controller = ControllerMode::None;
    double control_dt = 0.005;
    int substeps = 1;
    double t_end = 1.0;
    double theta0 = 0.0;
    // One-off kick of the pitch rate (a shove), applied at push_time.
    double push_time = 0.0;
    double push_theta_dot = 0.0;
    // Velocity setpoint (cascade only): velocity_ref from velocity_ref_time on.
    double velocity_ref = 0.0;
    double velocity_ref_time = 0.0;
};

inline Setup load_setup(const Config& cfg) {
    Setup setup;
    setup.plant = load_params(cfg);
    setup.gains.kp = static_cast<ctrl::Real>(get(cfg, "kp"));
    setup.gains.ki = static_cast<ctrl::Real>(get(cfg, "ki"));
    setup.gains.kd = static_cast<ctrl::Real>(get(cfg, "kd"));
    setup.gains.torque_limit =
        static_cast<ctrl::Real>(get(cfg, "torque_limit"));
    setup.velocity_gains.kp = static_cast<ctrl::Real>(get(cfg, "kv"));
    setup.velocity_gains.ki = static_cast<ctrl::Real>(get(cfg, "kiv"));
    setup.velocity_gains.angle_limit =
        static_cast<ctrl::Real>(get(cfg, "angle_limit"));
    setup.controller = static_cast<ControllerMode>(
        static_cast<int>(get(cfg, "controller")));
    setup.control_dt = 1.0 / get(cfg, "control_rate_hz");
    setup.substeps = static_cast<int>(get(cfg, "plant_substeps"));
    setup.t_end = get(cfg, "t_end");
    setup.theta0 = get(cfg, "theta0");
    setup.push_time = get(cfg, "push_time");
    setup.push_theta_dot = get(cfg, "push_theta_dot");
    setup.velocity_ref = get(cfg, "velocity_ref");
    setup.velocity_ref_time = get(cfg, "velocity_ref_time");
    if (setup.controller == ControllerMode::Lqr) {
        const auto lqr_value = [&](const char* key) {
            const double value = get(cfg, key);
            if (!std::isfinite(value) ||
                std::abs(value) > std::numeric_limits<ctrl::Real>::max()) {
                throw std::runtime_error(
                    std::string("LQR config value must be finite and fit ") +
                    "the controller scalar: " + key);
            }
            return static_cast<ctrl::Real>(value);
        };
        setup.lqr_gains.kx = lqr_value("lqr_kx");
        setup.lqr_gains.kv = lqr_value("lqr_kv");
        setup.lqr_gains.ktheta = lqr_value("lqr_ktheta");
        setup.lqr_gains.komega = lqr_value("lqr_komega");
        setup.lqr_gains.torque_limit = lqr_value("torque_limit");
        if (setup.velocity_ref != 0.0) {
            throw std::runtime_error(
                "LQR regulates zero position; velocity_ref must be zero "
                "(velocity tracking requires cascade mode 2)");
        }
    }
    return setup;
}

// Sensor step: ideal for now; noise and filtering will go here.
inline ctrl::Measurement measure(const State& s) {
    using ctrl::Real;
    return {static_cast<Real>(s[2]), static_cast<Real>(s[3]),
            static_cast<Real>(s[1]), static_cast<Real>(s[0])};
}

// Runs the loop: push, sense, control (torque held over the control period),
// integrate. `log(t, state, tau)` is called once per control period.
// Returns true if the robot fell over (|theta| >= 90 deg).
template <typename Logger>
bool simulate(const Setup& setup, Logger&& log) {
    const double fall_angle = std::acos(-1.0) / 2.0;
    ctrl::AnglePid pid(setup.gains);
    ctrl::Cascade cascade(setup.gains, setup.velocity_gains);
    ctrl::Lqr lqr(setup.lqr_gains);
    State s{0.0, 0.0, setup.theta0, 0.0};
    bool pushed = false;

    const long steps = static_cast<long>(std::llround(setup.t_end /
                                                      setup.control_dt));
    for (long k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) * setup.control_dt;
        if (!pushed && t >= setup.push_time) {
            s[3] += setup.push_theta_dot;
            pushed = true;
        }

        const auto dt = static_cast<ctrl::Real>(setup.control_dt);
        double tau = 0.0;
        if (setup.controller == ControllerMode::AnglePid) {
            tau = pid.step(measure(s), dt);
        } else if (setup.controller == ControllerMode::Cascade) {
            const bool ref_active = t >= setup.velocity_ref_time;
            cascade.set_velocity_setpoint(
                static_cast<ctrl::Real>(ref_active ? setup.velocity_ref : 0.0));
            tau = cascade.step(measure(s), dt);
        } else if (setup.controller == ControllerMode::Lqr) {
            tau = lqr.step(measure(s), dt);
        }
        log(t, s, tau);

        if (std::abs(s[2]) >= fall_angle) {
            return true;
        }
        const double dt_plant = setup.control_dt / setup.substeps;
        for (int i = 0; i < setup.substeps; ++i) {
            s = rk4_step(setup.plant, s, tau, dt_plant);
        }
    }
    return false;
}

}  // namespace minirobi
