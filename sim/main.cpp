// Usage: minirobi_sim <config.cfg> <out.csv>
// Open-loop (zero torque) run of the robot; logs one CSV row per control
// period.

#include <cmath>
#include <fstream>
#include <iostream>
#include <string>

#include "config.hpp"

using minirobi::get;

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: " << argv[0] << " <config.cfg> <out.csv>\n";
        return 2;
    }
    try {
        const auto cfg = minirobi::read_config(argv[1]);
        const auto p = minirobi::load_params(cfg);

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
