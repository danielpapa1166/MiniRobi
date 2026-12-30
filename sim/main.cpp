// Usage: minirobi_sim <config.cfg> <out.csv>
// Open-loop (zero torque) run of the robot; logs one CSV row per control
// period.

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>

#include "plant.hpp"

namespace {

std::map<std::string, double> read_config(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("cannot open config: " + path);
    }
    std::map<std::string, double> values;
    std::string line;
    while (std::getline(in, line)) {
        line = line.substr(0, line.find('#'));
        const auto eq = line.find('=');
        if (eq == std::string::npos) {
            continue;
        }
        std::string key = line.substr(0, eq);
        key.erase(key.find_last_not_of(" \t") + 1);
        key.erase(0, key.find_first_not_of(" \t"));
        values[key] = std::stod(line.substr(eq + 1));
    }
    return values;
}

double get(const std::map<std::string, double>& cfg, const std::string& key) {
    const auto it = cfg.find(key);
    if (it == cfg.end()) {
        throw std::runtime_error("missing config key: " + key);
    }
    return it->second;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: " << argv[0] << " <config.cfg> <out.csv>\n";
        return 2;
    }
    try {
        const auto cfg = read_config(argv[1]);
        minirobi::Params p;
        p.wheel_mass = get(cfg, "wheel_mass");
        p.wheel_radius = get(cfg, "wheel_radius");
        p.wheel_inertia = get(cfg, "wheel_inertia");
        p.body_mass = get(cfg, "body_mass");
        p.body_com_height = get(cfg, "body_com_height");
        p.body_inertia = get(cfg, "body_inertia");
        p.gravity = get(cfg, "gravity");

        const double control_dt = 1.0 / get(cfg, "control_rate_hz");
        const int substeps = static_cast<int>(get(cfg, "plant_substeps"));
        const double t_end = get(cfg, "t_end");
        const double fall_angle = std::acos(-1.0) / 2.0;

        std::ofstream out(argv[2]);
        if (!out) {
            throw std::runtime_error(std::string("cannot open output: ") +
                                     argv[2]);
        }
        out.precision(9);
        for (const auto& [key, value] : cfg) {
            out << "# " << key << " = " << value << "\n";
        }
        out << "t,x,x_dot,theta,theta_dot,tau\n";

        minirobi::State s{0.0, 0.0, get(cfg, "theta0"), 0.0};
        const long steps = static_cast<long>(std::llround(t_end / control_dt));
        for (long k = 0; k <= steps; ++k) {
            const double tau = 0.0;  // no controller yet: free fall
            out << k * control_dt << "," << s[0] << "," << s[1] << "," << s[2]
                << "," << s[3] << "," << tau << "\n";
            if (std::abs(s[2]) >= fall_angle) {
                break;
            }
            for (int i = 0; i < substeps; ++i) {
                s = minirobi::rk4_step(p, s, tau, control_dt / substeps);
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
