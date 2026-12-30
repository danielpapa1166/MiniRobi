#pragma once

#include <array>
#include <cmath>

namespace minirobi {

struct Params {
    double wheel_mass = 0.10;
    double wheel_radius = 0.04;
    double wheel_inertia = 8.0e-5;
    double body_mass = 0.80;
    double body_com_height = 0.08;
    double body_inertia = 1.7e-3;
    double gravity = 9.81;
};

// [x, x_dot, theta, theta_dot]: wheel position, forward lean from upright.
using State = std::array<double, 4>;

// Lumped inertia terms of the equations of motion (see the model derivation).
struct Lumped {
    double a;  // effective total mass, wheel rotation included
    double b;  // coupling between driving and tilting
    double c;  // body inertia about the axle
};

inline Lumped lump(const Params& p) {
    const double r = p.wheel_radius;
    const double l = p.body_com_height;
    return {p.wheel_mass + p.wheel_inertia / (r * r) + p.body_mass,
            p.body_mass * l,
            p.body_inertia + p.body_mass * l * l};
}

// Planar wheeled inverted pendulum, rolling without slipping, torque `tau`
// acts between wheels and body (positive accelerates forward).
inline State derivative(const Params& p, const State& s, double tau) {
    const auto [a, b, c] = lump(p);

    const double sin_th = std::sin(s[2]);
    const double cos_th = std::cos(s[2]);
    const double th_dot = s[3];

    // [a, b cos; b cos, c] * [xdd; thdd] = [rhs1; rhs2]
    const double rhs1 = tau / p.wheel_radius + b * sin_th * th_dot * th_dot;
    const double rhs2 =
        -tau + p.body_mass * p.gravity * p.body_com_height * sin_th;

    const double det = a * c - b * b * cos_th * cos_th;
    const double xdd = (c * rhs1 - b * cos_th * rhs2) / det;
    const double thdd = (a * rhs2 - b * cos_th * rhs1) / det;
    return {s[1], xdd, s[3], thdd};
}

inline State rk4_step(const Params& p, const State& s, double tau, double dt) {
    auto advance = [](const State& y, const State& k, double h) {
        State r{};
        for (std::size_t i = 0; i < r.size(); ++i) {
            r[i] = y[i] + h * k[i];
        }
        return r;
    };
    const State k1 = derivative(p, s, tau);
    const State k2 = derivative(p, advance(s, k1, 0.5 * dt), tau);
    const State k3 = derivative(p, advance(s, k2, 0.5 * dt), tau);
    const State k4 = derivative(p, advance(s, k3, dt), tau);
    State r{};
    for (std::size_t i = 0; i < r.size(); ++i) {
        r[i] = s[i] + dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
    }
    return r;
}

// Kinetic + potential energy, constant for tau = 0 (validates the model).
inline double energy(const Params& p, const State& s) {
    const auto [a, b, c] = lump(p);
    const double kinetic = 0.5 * a * s[1] * s[1] +
                           b * std::cos(s[2]) * s[1] * s[3] +
                           0.5 * c * s[3] * s[3];
    const double potential =
        p.body_mass * p.gravity * p.body_com_height * std::cos(s[2]);
    return kinetic + potential;
}

}  // namespace minirobi
