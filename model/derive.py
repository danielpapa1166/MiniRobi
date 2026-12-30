"""Symbolic derivation of the MiniRobi model with sympy.

Independent of the hand-derived C++ model: here the Lagrangian uses the
wheel angle phi and the lean angle theta as generalized coordinates (x = r*phi)
and the torque enters as a generalized force, so no 1/r bookkeeping is needed.

usage: python3 model/derive.py     prints equations, A, B and the poles
"""
import sympy as sp

STATE = sp.symbols("x x_dot theta theta_dot")
TAU = sp.Symbol("tau")
PARAMS = sp.symbols("m_w r I_w m l I g", positive=True)


def derive():
    """Returns a dict with the nonlinear model f, the linearization A, B."""
    m_w, r, I_w, m, l, I, g = PARAMS
    t = sp.Symbol("t")
    phi = sp.Function("phi")(t)
    th = sp.Function("theta")(t)

    # Rolling without slipping; body CoM sits at distance l from the axle.
    x = r * phi
    cx = x + l * sp.sin(th)
    cy = l * sp.cos(th)

    kinetic = (
        m_w / 2 * x.diff(t) ** 2
        + I_w / 2 * phi.diff(t) ** 2
        + m / 2 * (cx.diff(t) ** 2 + cy.diff(t) ** 2)
        + I / 2 * th.diff(t) ** 2
    )
    potential = m * g * cy
    lagrangian = kinetic - potential

    # Motor torque: +tau on the wheel, reaction -tau on the body (virtual work
    # tau*dphi - tau*dtheta).
    generalized_forces = {phi: TAU, th: -TAU}
    equations = [
        sp.diff(lagrangian.diff(q.diff(t)), t)
        - lagrangian.diff(q)
        - generalized_forces[q]
        for q in (phi, th)
    ]

    # Replace functions of time by plain symbols.
    phi_d, phi_dd, th_d, th_dd = sp.symbols("phi_d phi_dd th_d th_dd")
    theta = STATE[2]
    replacements = [
        (phi.diff(t, 2), phi_dd),
        (th.diff(t, 2), th_dd),
        (phi.diff(t), phi_d),
        (th.diff(t), th_d),
        (th, theta),
    ]
    equations = [e.subs(replacements) for e in equations]
    solution = sp.solve(equations, [phi_dd, th_dd], dict=True)[0]

    x_dot, theta_dot = STATE[1], STATE[3]
    to_state = [(phi_d, x_dot / r), (th_d, theta_dot)]
    x_ddot = sp.simplify((r * solution[phi_dd]).subs(to_state))
    theta_ddot = sp.simplify(solution[th_dd].subs(to_state))

    f = sp.Matrix([x_dot, x_ddot, theta_dot, theta_ddot])
    upright = {s: 0 for s in STATE}
    upright[TAU] = 0
    A = sp.simplify(f.jacobian(STATE).subs(upright))
    B = sp.simplify(f.diff(TAU).subs(upright))
    return {"f": f, "A": A, "B": B}


def unstable_pole_squared():
    """Closed form of the squared unstable pole, in the lumped terms a, b, c."""
    m_w, r, I_w, m, l, I, g = PARAMS
    a = m_w + I_w / r**2 + m
    b = m * l
    c = I + m * l**2
    return a * m * g * l / (a * c - b**2)


def main():
    model = derive()
    print("x_ddot     =", model["f"][1])
    print("theta_ddot =", model["f"][3])
    print("A =", model["A"])
    print("B =", model["B"])

    s = sp.Symbol("s")
    poly = sp.factor((s * sp.eye(4) - model["A"]).det())
    print("det(sI - A) =", poly)
    expected = sp.expand(s**2 * (s**2 - unstable_pole_squared()))
    ok = sp.simplify(sp.expand(poly) - expected) == 0
    print("poles: 0, 0, +/- sqrt(a m g l / (a c - b^2)):", ok)
    if not ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
