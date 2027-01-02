// Usage: minirobi_sim <config.cfg> <out.csv> [key=value ...]
// Runs the closed-loop (or, with controller = 0, free-fall) scenario from the
// config and logs one CSV row per control period.

#include <fstream>
#include <iostream>
#include <string>

#include "simulation.hpp"

int main(int argc, char** argv) {
    if (argc < 3) {
        std::cerr << "usage: " << argv[0]
                  << " <config.cfg> <out.csv> [key=value ...]\n";
        return 2;
    }
    try {
        auto cfg = minirobi::read_config(argv[1]);
        for (int i = 3; i < argc; ++i) {
            const std::string argument(argv[i]);
            const auto eq = argument.find('=');
            if (eq == std::string::npos || eq == 0) {
                throw std::runtime_error("expected key=value: " + argument);
            }
            std::size_t parsed = 0;
            const auto text = argument.substr(eq + 1);
            const double value = std::stod(text, &parsed);
            if (parsed != text.size()) {
                throw std::runtime_error(
                    "invalid numeric override: " + argument);
            }
            cfg[argument.substr(0, eq)] = value;
        }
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
        out << "t,x,x_dot,theta,theta_dot,tau,v_cmd,v_ref,x_ref\n";

        minirobi::simulate(setup, [&](double t, const minirobi::State& s,
                                      double tau,
                                      const minirobi::ReferenceLog& ref) {
            out << t << "," << s[0] << "," << s[1] << "," << s[2] << ","
                << s[3] << "," << tau << "," << ref.v_cmd << ","
                << ref.v_ref << "," << ref.x_ref << "\n";
        });
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
