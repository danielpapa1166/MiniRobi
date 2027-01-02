#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "cascade.hpp"
#include "config.hpp"
#include "lqr.hpp"
#include "pid.hpp"
#include "plant.hpp"

namespace minirobi {

enum class ControllerMode { None = 0, AnglePid = 1, Cascade = 2, Lqr = 3 };

struct ScenarioEvent {
    double time = 0;
    double value = 0;
};

struct ReferenceLog {
    double v_cmd = 0;
    double v_ref = 0;
    double x_ref = 0;
};

struct Setup {
    Params plant;
    ctrl::PidGains gains;
    ctrl::VelocityGains velocity_gains;
    ctrl::LqrGains lqr_gains;
    ctrl::ReferenceLimits reference_limits;
    ControllerMode controller = ControllerMode::None;
    double control_dt = 0.005;
    int substeps = 1;
    double t_end = 1.0;
    double theta0 = 0.0;
    // One-off kick of the pitch rate (a shove), applied at push_time.
    double push_time = 0.0;
    double push_theta_dot = 0.0;
    // Raw velocity command: LQR shapes it; cascade uses it directly.
    double velocity_ref = 0.0;
    double velocity_ref_time = 0.0;
    double velocity_ref_stop_time = -1.0;  // negative disables the stop event
    std::vector<ScenarioEvent> velocity_changes;
    std::vector<ScenarioEvent> pushes;
};

inline double finite_config(const Config& cfg, const std::string& key) {
    const double value = get(cfg, key);
    if (!std::isfinite(value)) {
        throw std::runtime_error("config value must be finite: " + key);
    }
    return value;
}

inline ctrl::Real controller_value(double value, const std::string& key) {
    if (!std::isfinite(value) ||
        std::abs(value) > std::numeric_limits<ctrl::Real>::max()) {
        throw std::runtime_error(
            "config value must be finite and fit the controller scalar: " +
            key);
    }
    return static_cast<ctrl::Real>(value);
}

// Additional events use paired keys, e.g. velocity_ref_2/velocity_ref_time_2.
inline std::vector<ScenarioEvent> extra_events(
    const Config& cfg, const std::string& value_key,
    const std::string& time_key) {
    std::set<std::string> suffixes;
    for (const auto& entry : cfg) {
        for (const auto& prefix : {value_key + "_", time_key + "_"}) {
            if (entry.first.compare(0, prefix.size(), prefix) != 0) {
                continue;
            }
            const auto suffix = entry.first.substr(prefix.size());
            if (!suffix.empty() && suffix.find_first_not_of("0123456789") ==
                                       std::string::npos) {
                if (suffix.front() == '0' || suffix == "1") {
                    throw std::runtime_error(
                        "event suffix must be an integer >= 2: " + entry.first);
                }
                suffixes.insert(suffix);
            }
        }
    }
    std::vector<ScenarioEvent> events;
    for (const auto& suffix : suffixes) {
        const auto key = value_key + "_" + suffix;
        const auto time = time_key + "_" + suffix;
        const double value = finite_config(cfg, key);
        const double at = finite_config(cfg, time);
        controller_value(value, key);
        if (at < 0) {
            throw std::runtime_error("event time must be nonnegative: " + time);
        }
        events.push_back({at, value});
    }
    return events;
}

inline void sort_events(std::vector<ScenarioEvent>& events) {
    std::stable_sort(events.begin(), events.end(),
                     [](const ScenarioEvent& a, const ScenarioEvent& b) {
                         return a.time < b.time;
                     });
}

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
    const double rate = finite_config(cfg, "control_rate_hz");
    if (rate <= 0 || !std::isfinite(1.0 / rate)) {
        throw std::runtime_error("control_rate_hz must give a positive period");
    }
    setup.control_dt = 1.0 / rate;
    if (controller_value(setup.control_dt, "control_rate_hz period") <= 0) {
        throw std::runtime_error("control_rate_hz period underflows scalar");
    }
    setup.substeps = static_cast<int>(get(cfg, "plant_substeps"));
    setup.t_end = get(cfg, "t_end");
    setup.theta0 = get(cfg, "theta0");
    setup.push_time = finite_config(cfg, "push_time");
    setup.push_theta_dot = finite_config(cfg, "push_theta_dot");
    setup.velocity_ref = finite_config(cfg, "velocity_ref");
    controller_value(setup.velocity_ref, "velocity_ref");
    setup.velocity_ref_time = finite_config(cfg, "velocity_ref_time");
    if (cfg.count("velocity_ref_stop_time") != 0) {
        setup.velocity_ref_stop_time = finite_config(
            cfg, "velocity_ref_stop_time");
    }
    setup.velocity_changes = extra_events(
        cfg, "velocity_ref", "velocity_ref_time");
    setup.pushes = extra_events(cfg, "push_theta_dot", "push_time");
    if (setup.controller == ControllerMode::Lqr) {
        const auto lqr_value = [&](const char* key) {
            return controller_value(get(cfg, key), key);
        };
        setup.lqr_gains.kx = lqr_value("lqr_kx");
        setup.lqr_gains.kv = lqr_value("lqr_kv");
        setup.lqr_gains.ktheta = lqr_value("lqr_ktheta");
        setup.lqr_gains.komega = lqr_value("lqr_komega");
        setup.lqr_gains.torque_limit = lqr_value("torque_limit");
        const auto limit = [&](const char* key, ctrl::Real fallback) {
            const auto it = cfg.find(key);
            const ctrl::Real value = it == cfg.end()
                ? fallback : controller_value(it->second, key);
            if (value <= 0) {
                throw std::runtime_error(
                    std::string("reference limit must be positive: ") + key);
            }
            return value;
        };
        auto& limits = setup.reference_limits;
        limits.max_speed = limit("lqr_max_speed", limits.max_speed);
        limits.max_accel = limit("lqr_max_accel", limits.max_accel);
        limits.max_position_lead = limit(
            "lqr_max_position_lead", limits.max_position_lead);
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
// integrate. Logger may accept (t, state, tau, ReferenceLog) or the legacy
// (t, state, tau). References are the values actually used for that row.
// Returns true if the robot fell over (|theta| >= 90 deg).
template <typename Logger>
bool simulate(const Setup& setup, Logger&& log) {
    const double fall_angle = std::acos(-1.0) / 2.0;
    ctrl::AnglePid pid(setup.gains);
    ctrl::Cascade cascade(setup.gains, setup.velocity_gains);
    ctrl::Lqr lqr(setup.lqr_gains);
    ctrl::LongitudinalReferenceGenerator reference(setup.reference_limits);
    State s{0.0, 0.0, setup.theta0, 0.0};
    reference.reset(measure(s).wheel_position);
    auto commands = setup.velocity_changes;
    commands.push_back({setup.velocity_ref_time, setup.velocity_ref});
    if (setup.velocity_ref_stop_time >= 0) {
        commands.push_back({setup.velocity_ref_stop_time, 0});
    }
    sort_events(commands);
    auto pushes = setup.pushes;
    pushes.push_back({setup.push_time, setup.push_theta_dot});
    sort_events(pushes);
    std::size_t next_command = 0;
    std::size_t next_push = 0;
    double command = 0;

    const long steps = static_cast<long>(std::llround(setup.t_end /
                                                      setup.control_dt));
    for (long k = 0; k <= steps; ++k) {
        const double t = static_cast<double>(k) * setup.control_dt;
        while (next_push < pushes.size() && t >= pushes[next_push].time) {
            s[3] += pushes[next_push].value;
            ++next_push;
        }
        while (next_command < commands.size() &&
               t >= commands[next_command].time) {
            command = commands[next_command].value;
            ++next_command;
        }

        const auto dt = static_cast<ctrl::Real>(setup.control_dt);
        const auto measurement = measure(s);
        ReferenceLog used{command, 0, 0};
        double tau = 0.0;
        if (setup.controller == ControllerMode::AnglePid) {
            tau = pid.step(measure(s), dt);
        } else if (setup.controller == ControllerMode::Cascade) {
            cascade.set_velocity_setpoint(static_cast<ctrl::Real>(command));
            used.v_ref = command;
            tau = cascade.step(measure(s), dt);
        } else if (setup.controller == ControllerMode::Lqr) {
            if (!reference.set_velocity_command(
                    static_cast<ctrl::Real>(command))) {
                throw std::runtime_error("velocity command must be finite");
            }
            const auto target = reference.update_velocity(dt);
            used.v_ref = target.velocity;
            used.x_ref = target.position;
            tau = lqr.step(measurement, dt, target);
        }
        if constexpr (std::is_invocable_v<Logger, double, const State&, double,
                                          const ReferenceLog&>) {
            log(t, s, tau, used);
        } else {
            log(t, s, tau);
        }

        if (std::abs(s[2]) >= fall_angle) {
            return true;
        }
        if (setup.controller == ControllerMode::Lqr) {
            reference.advance(measurement.wheel_position, dt);
        }
        const double dt_plant = setup.control_dt / setup.substeps;
        for (int i = 0; i < setup.substeps; ++i) {
            s = rk4_step(setup.plant, s, tau, dt_plant);
        }
    }
    return false;
}

}  // namespace minirobi
