"""Cross-check the C++ plant model against the sympy derivation.

A. nonlinear equations: sympy f vs C++ derivative() at random states
B. linearization: symbolic A, B vs finite-difference Jacobian of the C++ model
C. dynamics: free-fall CSV from the C++ sim for a tiny lean vs the linear
   model, and the measured growth rate vs the unstable pole of A

usage: python3 model/validate.py --probe build/model_probe \\
           --sim build/minirobi_sim [--config config/robot.cfg]
"""
import argparse
import pathlib
import subprocess
import sys
import tempfile

import numpy as np
import scipy.linalg
import sympy as sp

sys.path.insert(0, str(pathlib.Path(__file__).parent))
import derive  # noqa: E402

PARAM_KEYS = [
    "wheel_mass",
    "wheel_radius",
    "wheel_inertia",
    "body_mass",
    "body_com_height",
    "body_inertia",
    "gravity",
]


def read_config(path):
    values = {}
    for line in pathlib.Path(path).read_text().splitlines():
        line = line.split("#")[0]
        if "=" in line:
            key, value = line.split("=")
            values[key.strip()] = float(value)
    return values


def run_probe(probe, config, rows):
    """rows: (n, 5) array of x, x_dot, theta, theta_dot, tau."""
    text = "\n".join(" ".join(f"{v:.17g}" for v in row) for row in rows)
    out = subprocess.run(
        [probe, config], input=text, capture_output=True, text=True, check=True
    ).stdout
    return np.array(
        [[float(v) for v in line.split()] for line in out.splitlines()]
    )


def check(name, error, tolerance):
    ok = error <= tolerance
    status = "PASS" if ok else "FAIL"
    print(f"{status}  {name}: {error:.3e} (limit {tolerance:.0e})")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--probe", required=True)
    ap.add_argument("--sim", required=True)
    ap.add_argument("--config", default="config/robot.cfg")
    args = ap.parse_args()

    cfg = read_config(args.config)
    values = [cfg[k] for k in PARAM_KEYS]
    model = derive.derive()
    subs = dict(zip(derive.PARAMS, values))
    state_and_input = [*derive.STATE, derive.TAU]
    f = sp.lambdify(state_and_input, model["f"].subs(subs), "numpy")
    A = np.array(model["A"].subs(subs).evalf(), dtype=float)
    B = np.array(model["B"].subs(subs).evalf(), dtype=float)
    results = []

    # A. nonlinear equations at random operating points
    rng = np.random.default_rng(1)
    n = 500
    rows = np.column_stack(
        [
            rng.uniform(-1, 1, n),
            rng.uniform(-2, 2, n),
            rng.uniform(-1.5, 1.5, n),
            rng.uniform(-20, 20, n),
            rng.uniform(-1, 1, n),
        ]
    )
    cpp = run_probe(args.probe, args.config, rows)[:, :4]
    sym = np.array([np.ravel(f(*row)) for row in rows])
    error = np.max(np.abs(cpp - sym) / (1.0 + np.abs(sym)))
    results.append(check("A nonlinear f: C++ vs sympy", error, 1e-12))

    # B. linearization vs central finite differences of the C++ model
    eps = 1e-6
    upright = np.zeros(5)
    perturbed = []
    for i in range(5):
        for sign in (1.0, -1.0):
            row = upright.copy()
            row[i] += sign * eps
            perturbed.append(row)
    out = run_probe(args.probe, args.config, np.array(perturbed))[:, :4]
    jac = np.column_stack(
        [(out[2 * i] - out[2 * i + 1]) / (2 * eps) for i in range(5)]
    )
    scale = 1.0 + np.abs(np.column_stack([A, B]))
    error = np.max(np.abs(jac - np.column_stack([A, B])) / scale)
    results.append(check("B Jacobian: C++ FD vs symbolic A,B", error, 1e-6))

    poles = np.linalg.eigvals(A)
    unstable = float(np.max(poles.real))
    print(f"      poles of A: {np.sort_complex(poles)}")
    print(f"      unstable pole = {unstable:.4f} rad/s")

    # C. free fall of a tiny lean, C++ sim vs linear model
    theta0 = 1e-4
    t_end = 0.3
    text = pathlib.Path(args.config).read_text()
    with tempfile.TemporaryDirectory() as tmp:
        config = pathlib.Path(tmp) / "small.cfg"
        config.write_text(
            text
            + f"\ntheta0 = {theta0}\nt_end = {t_end}\n"
            + "controller = 0\npush_theta_dot = 0\n"
        )
        csv = pathlib.Path(tmp) / "run.csv"
        subprocess.run([args.sim, str(config), str(csv)], check=True)
        header = sum(
            1 for line in csv.read_text().splitlines() if line.startswith("#")
        )
        data = np.genfromtxt(csv, delimiter=",", names=True, skip_header=header)

    x0 = np.array([0.0, 0.0, theta0, 0.0])
    linear = np.array(
        [scipy.linalg.expm(A * t) @ x0 for t in data["t"]]
    )
    sim = np.column_stack(
        [data["x"], data["x_dot"], data["theta"], data["theta_dot"]]
    )
    error = np.max(np.abs(sim - linear) / np.max(np.abs(linear), axis=0))
    results.append(check("C1 free fall: C++ sim vs linear model", error, 1e-3))

    half = len(data["t"]) // 2
    log_theta = np.log(np.abs(data["theta"][half:]))
    rate = np.polyfit(data["t"][half:], log_theta, 1)[0]
    error = abs(rate - unstable) / unstable
    print(f"      measured growth rate = {rate:.4f} rad/s")
    results.append(check("C2 growth rate vs unstable pole", error, 1e-2))

    if not all(results):
        raise SystemExit(1)
    print("all model checks passed")


if __name__ == "__main__":
    main()
