// Usage: minirobi_sim <config.cfg> <out.csv>
// Runs the closed-loop (or, with controller = 0, free-fall) scenario from the
// config and logs one CSV row per control period.

#include <fstream>
#include <iostream>
#include <string>

#include "simulation.hpp"

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: " << argv[0] << " <config.cfg> <out.csv>\n";
        return 2;
    }
    try {
        const auto cfg = minirobi::read_config(argv[1]);
        const auto setup = minirobi::load_setup(cfg);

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

        minirobi::simulate(setup, [&](double t, const minirobi::State& s,
                                      double tau) {
            out << t << "," << s[0] << "," << s[1] << "," << s[2] << ","
                << s[3] << "," << tau << "\n";
        });
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
