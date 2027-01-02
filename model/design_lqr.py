"""Offline discrete LQR design from the existing symbolic MiniRobi model.

Requires NumPy, SciPy and SymPy; the C++ runtime has no Python dependency.
Usage: python3 model/design_lqr.py --config config/robot.cfg [--check]
"""

import argparse
import sys

import numpy as np
from scipy.linalg import expm, solve_discrete_are

import derive
from config import PARAM_KEYS, read_config

Q_KEYS = ("lqr_q_x", "lqr_q_v", "lqr_q_theta", "lqr_q_omega")
GAIN_KEYS = ("lqr_kx", "lqr_kv", "lqr_ktheta", "lqr_komega")


def finite_value(cfg, key):
    if key not in cfg:
        raise ValueError(f"missing config key: {key}")
    value = cfg[key]
    if not np.isfinite(value):
        raise ValueError(f"{key} must be finite")
    return value


def design(cfg):
    """Return a checked ZOH/DARE design in [x, x_dot, theta, theta_dot]."""
    values = [finite_value(cfg, key) for key in PARAM_KEYS]
    for key, value in zip(PARAM_KEYS, values):
        if value <= 0:
            raise ValueError(f"{key} must be positive")
    m_w, r, I_w, m, l, I, _ = values
    a = m_w + I_w / r**2 + m
    b = m * l
    c = I + m * l**2
    determinant = a * c - b * b
    if not np.isfinite(determinant) or determinant <= 0:
        raise ValueError("upright inertia determinant D must be positive")

    rate = finite_value(cfg, "control_rate_hz")
    if rate <= 0:
        raise ValueError("control_rate_hz must be positive")
    Ts = 1.0 / rate
    if not np.isfinite(Ts) or Ts <= 0:
        raise ValueError("sample period must be finite and positive")
    weights = [finite_value(cfg, key) for key in Q_KEYS]
    for key, value in zip(Q_KEYS, weights):
        if value < 0:
            raise ValueError(f"{key} must be nonnegative")
    effort = finite_value(cfg, "lqr_r")
    if effort <= 0:
        raise ValueError("lqr_r must be positive")
    Q = np.diag(weights)
    R = np.array([[effort]], dtype=np.float64)

    model = derive.derive()
    substitutions = dict(zip(derive.PARAMS, values))
    A = np.array(model["A"].subs(substitutions), dtype=np.float64)
    B = np.array(model["B"].subs(substitutions), dtype=np.float64)
    block = np.zeros((5, 5), dtype=np.float64)
    block[:4, :4] = A
    block[:4, 4:5] = B
    discrete = expm(Ts * block)
    Ad, Bd = discrete[:4, :4], discrete[:4, 4:5]
    if not all(np.isfinite(v).all() for v in (A, B, Ad, Bd)):
        raise ValueError("linearization/discretization produced nonfinite data")
    controllability = np.column_stack(
        [np.linalg.matrix_power(Ad, i) @ Bd for i in range(4)]
    )
    # NumPy's SVD tolerance scales with matrix size and largest singular value.
    rank = np.linalg.matrix_rank(controllability)
    if rank != 4:
        raise ValueError(f"discrete controllability rank is {rank}, expected 4")

    P = solve_discrete_are(Ad, Bd, Q, R)
    K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
    residual = Ad.T @ P @ Ad - P - Ad.T @ P @ Bd @ K + Q
    relative_residual = np.linalg.norm(residual, ord="fro") / max(
        1.0, np.linalg.norm(P, ord="fro"), np.linalg.norm(Q, ord="fro")
    )
    if not np.isfinite(relative_residual) or relative_residual > 1e-8:
        raise ValueError(f"DARE residual too large: {relative_residual:.3g}")
    if not np.isfinite(K).all():
        raise ValueError("DARE produced nonfinite gains")
    poles = np.linalg.eigvals(Ad - Bd @ K)
    if not np.isfinite(poles).all() or not np.all(np.abs(poles) < 1):
        raise ValueError(
            f"closed-loop poles must be inside unit circle: {poles}"
        )
    return dict(
        A=A, B=B, Ad=Ad, Bd=Bd, Q=Q, R=R, Ts=Ts, rank=rank,
        K=K, poles=poles, residual=relative_residual,
    )


def check_gains(cfg, K):
    stored = np.array([finite_value(cfg, key) for key in GAIN_KEYS])
    if not np.allclose(stored, K.ravel(), rtol=1e-5, atol=1e-7):
        raise ValueError(
            "stored LQR gains are stale; regenerate with model/design_lqr.py "
            "and replace the config gain block"
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/robot.cfg")
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    try:
        cfg = read_config(args.config)
        result = design(cfg)
        with np.printoptions(precision=12, linewidth=78):
            print("State order: [x, x_dot, theta, theta_dot]; tau = -K @ state")
            print(f"Sample period: {result['Ts']:.12g} s (ZOH)")
            for name in ("A", "B", "Ad", "Bd", "Q", "R", "K"):
                print(f"{name} =\n{result[name]}")
            print("Continuous open-loop poles:",
                  np.linalg.eigvals(result["A"]))
            print("Discrete open-loop poles:",
                  np.linalg.eigvals(result["Ad"]))
            print("Discrete controllability rank:", result["rank"])
            print(f"Relative DARE residual: {result['residual']:.3e}")
            print("Discrete closed-loop poles:", result["poles"])
        print("\n# Generated by model/design_lqr.py; "
              "state order: x, v, theta, omega")
        for key, gain in zip(GAIN_KEYS, result["K"].ravel()):
            print(f"{key} = {gain:.12g}")
        if args.check:
            check_gains(cfg, result["K"])
            print("Stored LQR gains match the current design.")
    except (OSError, ValueError, OverflowError, np.linalg.LinAlgError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
