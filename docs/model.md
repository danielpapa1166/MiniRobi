# Model of the wheeled inverted pendulum

Planar model of a two-wheeled self-balancing robot, both wheels and motors
lumped into one. Code: [`sim/plant.hpp`](../sim/plant.hpp) (C++ model used by
the simulation), [`model/derive.py`](../model/derive.py) (independent sympy
derivation), [`model/validate.py`](../model/validate.py) (cross-check).

## Coordinates and sign convention

```
                 CoM (mass m, inertia I)
                  ●
                 /|
              l / |        theta > 0: leaning forward (towards +x)
               / th
  -----------●--------- axle at position x
           ,-'`-.   tau   wheel: mass m_w, inertia I_w, radius r
          \      /        rolls without slipping, x = r*phi
  ===========================> x
```

- State: `[x, x_dot, theta, theta_dot]`; `theta = 0` is upright.
- Input `tau`: motor torque between wheels and body. `tau > 0` pushes the
  wheels forward (`+tau` on the wheel, reaction `-tau` on the body).
- Virtual work: `dW = tau*dphi - tau*dtheta = (tau/r)*dx - tau*dtheta`.

## Derivation (Lagrange)

Body CoM position `(x + l sin(theta), l cos(theta))`.

```
T = 1/2 m_w xd^2 + 1/2 I_w (xd/r)^2
  + 1/2 m ((xd + l cos(th) thd)^2 + (l sin(th) thd)^2) + 1/2 I thd^2
V = m g l cos(th)
```

With `a = m_w + I_w/r^2 + m`, `b = m l`, `c = I + m l^2`:

```
a xdd + b cos(th) thdd - b sin(th) thd^2 =  tau/r
b cos(th) xdd + c thdd - m g l sin(th)   = -tau
```

The C++ model solves this 2x2 system for `xdd`, `thdd` and integrates with
RK4.

## Linearization about upright (theta = 0, tau = 0)

`sin(th) ~ th`, `cos(th) ~ 1`, `thd^2 ~ 0`, with `D = a c - b^2`:

```
thdd =  (a m g l / D) theta - ((a + b/r) / D) tau
xdd  = -(b m g l / D) theta + ((c + b r) / (r D)) tau
```

`model/derive.py` prints the exact `A` and `B`. The poles of `A` are
`0, 0, +/- sqrt(a m g l / D)`; for `config/robot.cfg` that is
**+/- 15.82 rad/s** (time constant 63 ms). The unstable pole is the open-loop
growth rate of a lean; the double pole at 0 is the free wheel position and
velocity (no restoring force on `x`).

## Validation (MR-2)

Run `ctest --test-dir build` (test `model_vs_sympy`) or
`python3 model/validate.py --probe build/model_probe --sim build/minirobi_sim`.

| Check | Compares | Result |
|---|---|---|
| A | sympy `f` vs C++ `derivative()`, 500 random states/torques | 1.7e-14 |
| B | symbolic `A`, `B` vs finite-difference Jacobian of the C++ model | 2.3e-12 |
| C1 | free-fall CSV (theta0 = 1e-4) vs linear model `expm(A t)` | 6e-5 |
| C2 | measured growth rate (15.78) vs unstable pole (15.82) | 0.3 % |

A deliberately flipped reaction-torque sign makes A and B fail, so the checks
are sensitive to sign errors.

Limits: both derivations share the modelling assumptions (rolling without
slipping, lumped wheels, no friction or motor dynamics). The checks verify the
math and the code, not the assumptions.

## Closed loop (MR-3)

`tau = Kp*theta + Kd*theta_dot` (+ optional integral). The lean dynamics
reduce exactly to `thdd = 250 theta - 1518 tau` for the default parameters
(48 mm wheels, see `config/robot.cfg`), so the closed loop is
`s^2 + 1518 Kd s + (1518 Kp - 250) = 0`: stable iff
`Kp > 0.165 N*m/rad` and `Kd > 0`. Defaults in `config/robot.cfg`: Kp = 1.0,
Kd = 0.037 (natural frequency about 36 rad/s, damping about 0.8).

The wheel position keeps its double pole at 0, so the robot balances but drifts
at constant velocity; this is what the outer velocity loop (MR-4) removes.

## Velocity loop (MR-4)

Cascade: `theta_ref = Kv*(v_ref - v) + Ki_v * integral(v_ref - v)`, clamped to
`angle_limit`, feeds the angle loop above (`controller/cascade.hpp`). Leaning
forward makes the robot accelerate forward (about 7 m/s^2 per rad for the
default parameters), so a positive velocity error asks for a positive lean.

Tuning was done on the linearized model with the loop closed (states
`x, v, theta, theta_dot` plus the velocity integrator):
- `x` keeps one pole at 0: velocity is controlled, position is not, so the
  robot settles at a standstill but not back at its start.
- The loop is **unstable above Kv of about 0.38**: the wheel first moves the
  wrong way when the robot leans (non-minimum phase), so the outer loop must
  stay slow compared with the inner one.
- Chosen `Kv = 0.25`, `Ki_v = 0.2` (about 1.5x margin): all non-zero poles are
  at -1.05 rad/s or faster, i.e. it takes about 4 s to settle.

Simulated (original 80 mm wheels, push 1.5 rad/s at 1.5 s, step at 6 s): after
the shove the drift decays to
under 1 mm/s by 6 s; the 0.2 m/s step at 6 s peaks at 0.23 m/s (about 17 %
overshoot) and settles. Peak torque stays below 0.06 N*m.
