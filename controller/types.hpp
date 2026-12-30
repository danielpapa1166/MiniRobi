#pragma once

// Portable controller interface: no heap, no I/O, no platform headers.
// The same code runs in the simulation and (later) on the target.

namespace minirobi {
namespace ctrl {

// Scalar type of all controller code. STM32 L4/F4 only have a
// single-precision FPU, so this is float; switch it here if needed.
using Real = float;

// What the real robot can measure (SI units). The simulation builds it from
// the plant state in a sensor step; on the target it comes from IMU/encoders.
struct Measurement {
    Real theta;           // rad, forward lean from upright
    Real theta_dot;       // rad/s, pitch rate (gyro)
    Real wheel_velocity;  // m/s
    Real wheel_position;  // m
};

// Symmetric clamp; limit <= 0 means unlimited.
inline Real clamp_symmetric(Real value, Real limit) {
    if (limit <= 0) {
        return value;
    }
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

}  // namespace ctrl
}  // namespace minirobi
