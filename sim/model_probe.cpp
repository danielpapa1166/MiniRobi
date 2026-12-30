// Usage: model_probe <config.cfg>   (reads stdin, writes stdout)
// Evaluates the C++ plant model for the Python validation in model/.
// Input line:  x x_dot theta theta_dot tau
// Output line: x_dot x_ddot theta_dot theta_ddot energy

#include <cstdio>
#include <iostream>

#include "config.hpp"

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: " << argv[0] << " <config.cfg>\n";
        return 2;
    }
    try {
        const auto p = minirobi::load_params(minirobi::read_config(argv[1]));
        minirobi::State s;
        double tau;
        while (std::cin >> s[0] >> s[1] >> s[2] >> s[3] >> tau) {
            const auto d = minirobi::derivative(p, s, tau);
            std::printf("%.17g %.17g %.17g %.17g %.17g\n", d[0], d[1], d[2],
                        d[3], minirobi::energy(p, s));
        }
    } catch (const std::exception& e) {
        std::cerr << "error: " << e.what() << "\n";
        return 1;
    }
    return 0;
}
