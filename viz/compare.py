"""Run cascade PID and LQR on one stationary disturbance scenario.

Usage: python3 viz/compare.py [--sim build/minirobi_sim] [--show]
"""

import argparse
import csv
import math
import pathlib
import subprocess
import sys
import tempfile

import numpy as np

from plots import plot_signals, read_log, save_figure

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from model.config import read_config  # noqa: E402

METRICS = (
    ("status", "Run status"),
    ("lean_settling_s", "Lean settling after last disturbance [s]"),
    ("velocity_settling_s", "Velocity settling after last disturbance [s]"),
    ("velocity_overshoot_m_s", "Velocity excursion / overshoot [m/s]"),
    ("peak_lean_rad", "Peak absolute lean [rad]"),
    ("peak_torque_nm", "Peak absolute torque [N m]"),
    ("rms_torque_nm", "RMS torque [N m]"),
    ("final_position_m", "Final position offset [m]"),
    ("saturation_percent", "Time at torque clamp [%]"),
)


def settling_time(t, signal, start, band, hold=0.5):
    """Time from start until every remaining sample is inside the band.

    Require at least hold seconds of observed in-band response. None means
    the recorded window cannot establish settling, including a late push.
    """
    first = int(np.searchsorted(t, start))
    outside = np.flatnonzero(np.abs(signal[first:]) > band)
    index = first
    if outside.size:
        index += int(outside[-1]) + 1
    if index >= len(t) or t[-1] - t[index] < hold - 1e-9:
        return None
    return float(t[index] - start)


def summarize(params, data, lean_band=0.005, velocity_band=0.01):
    """Metrics use SI units and the logged zero-order-held motor commands."""
    t = data["t"]
    dt = np.diff(t)
    duration = float(t[-1] - t[0])
    if len(t) < 2 or duration <= 0:
        raise ValueError("comparison needs at least two logged samples")
    period = 1.0 / params["control_rate_hz"]
    end = math.floor(params["t_end"] / period + 0.5) * period
    fell = bool(np.any(np.abs(data["theta"]) >= np.pi / 2))
    complete = abs(t[-1] - end) <= period * 1e-3 and abs(t[0]) < 1e-9
    regular = np.allclose(dt, period, rtol=1e-5, atol=1e-9)
    if fell:
        status = "fell"
    elif not complete or not regular:
        status = "incomplete"
    else:
        status = "completed"
    limit = params.get("torque_limit", 0)
    peak_torque = float(np.max(np.abs(data["tau"])))
    saturation = 0.0
    if limit > 0:
        at_limit = np.abs(data["tau"][:-1]) >= limit * (1 - 1e-6)
        saturation = float(100 * np.sum(dt[at_limit]) / duration)
        if peak_torque > limit * (1 + 1e-6):
            status = "torque limit exceeded"
    start = float(t[0])
    pushes = [
        value for key, value in params.items()
        if (key == "push_time" or key.startswith("push_time_"))
        and params.get("push_theta_dot" + key[len("push_time"):], 0) != 0
        and value <= end
    ]
    if pushes:
        # The simulator applies an off-grid push at the next control tick.
        push_index = int(np.searchsorted(t, max(0, max(pushes))))
        if push_index < len(t):
            start = float(t[push_index])
    settled = status == "completed"
    return {
        "status": status,
        "lean_settling_s": (
            settling_time(t, data["theta"], start, lean_band)
            if settled else None
        ),
        "velocity_settling_s": (
            settling_time(t, data["x_dot"], start, velocity_band)
            if settled else None
        ),
        # A zero reference has no meaningful percentage overshoot.
        "velocity_overshoot_m_s": float(np.max(np.abs(data["x_dot"]))),
        "peak_lean_rad": float(np.max(np.abs(data["theta"]))),
        "peak_torque_nm": peak_torque,
        "rms_torque_nm": float(np.sqrt(
            np.sum(data["tau"][:-1] ** 2 * dt) / duration,
        )),
        "final_position_m": float(data["x"][-1]),
        "saturation_percent": saturation,
    }


def metrics_table(results):
    lines = [
        "| Metric | Cascade PID | LQR |",
        "|---|---:|---:|",
    ]
    for key, label in METRICS:
        values = []
        for result in results:
            value = result[key]
            if value is None:
                values.append("not settled")
            elif isinstance(value, str):
                values.append(value)
            else:
                values.append(f"{value:.6g}")
        lines.append(f"| {label} | {' | '.join(values)} |")
    return "\n".join(lines)


def run_comparison(sim, config, output_dir, torque_limit=None):
    """Run identical configs with controller and zero-reference overrides."""
    sim = pathlib.Path(sim).resolve()
    if not sim.is_file():
        raise ValueError(
            f"simulator missing: {sim}; run cmake -S . -B build "
            "and cmake --build build first"
        )
    source = pathlib.Path(config).read_text()
    cfg = read_config(config)
    if not all(math.isfinite(value) for value in cfg.values()):
        raise ValueError("config values must be finite")
    for key in ("control_rate_hz", "t_end", "plant_substeps"):
        if cfg[key] <= 0:
            raise ValueError(f"{key} must be positive")
    if not cfg["plant_substeps"].is_integer():
        raise ValueError("plant_substeps must be an integer")
    output_dir = pathlib.Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    overrides = (
        "\n# Shared stationary comparison scenario\nvelocity_ref = 0\n"
    )
    for key in cfg:
        if (key.startswith("velocity_ref_") and
                key[len("velocity_ref_"):].isdigit()):
            overrides += f"{key} = 0\n"
    if torque_limit is not None:
        if not math.isfinite(torque_limit) or torque_limit < 0:
            raise ValueError("torque limit must be finite and nonnegative")
        overrides += f"torque_limit = {torque_limit:.17g}\n"
    runs = []
    with tempfile.TemporaryDirectory(prefix="minirobi-compare-") as tmp:
        for mode, name, label in (
            (2, "cascade", "Cascade PID"), (3, "lqr", "LQR"),
        ):
            path = pathlib.Path(tmp) / f"{name}.cfg"
            path.write_text(source + overrides + f"controller = {mode}\n")
            log = output_dir / f"{name}.csv"
            subprocess.run([str(sim), str(path), str(log)], check=True)
            params, data = read_log(log)
            runs.append((label, params, data))
    return runs


def positive(value):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("must be finite and positive")
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--sim", type=pathlib.Path,
                    default=ROOT / "build/minirobi_sim")
    ap.add_argument("--config", type=pathlib.Path,
                    default=ROOT / "config/robot.cfg")
    ap.add_argument("--output-dir", type=pathlib.Path,
                    default=ROOT / "build/comparison")
    ap.add_argument("--plot", type=pathlib.Path,
                    default=ROOT / "docs/comparison.png")
    ap.add_argument("--torque-limit", type=float,
                    help="override both clamps [N m]; 0 means unlimited")
    ap.add_argument("--lean-band", type=positive, default=0.005,
                    help="absolute settling band [rad] (default: 0.005)")
    ap.add_argument("--velocity-band", type=positive, default=0.01,
                    help="absolute settling band [m/s] (default: 0.01)")
    ap.add_argument("--show", action="store_true")
    args = ap.parse_args()

    import matplotlib

    if not args.show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    try:
        runs = run_comparison(
            args.sim, args.config, args.output_dir, args.torque_limit,
        )
        results = [
            summarize(params, data, args.lean_band, args.velocity_band)
            for _, params, data in runs
        ]
        table = metrics_table(results)
        note = (
            "Both runs use velocity_ref = 0. Settling is measured after "
            "the last disturbance, with at least 0.5 s in band.\n"
            f"Bands: lean +/-{args.lean_band:g} rad, velocity "
            f"+/-{args.velocity_band:g} m/s. Velocity overshoot is the "
            "peak absolute excursion from zero, in m/s.\n"
        )
        print(note + "\n" + table)
        (args.output_dir / "metrics.md").write_text(
            note + "\n" + table + "\n",
        )
        with (args.output_dir / "metrics.csv").open("w", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=[
                "controller", *(key for key, _ in METRICS),
            ])
            writer.writeheader()
            for (label, _, _), result in zip(runs, results):
                writer.writerow(dict(controller=label, **result))
        limit = runs[0][1].get("torque_limit", 0)
        fig, _ = plot_signals(
            runs, fields=("theta", "x_dot", "x", "tau"), columns=2,
            title=(
                "Cascade PID vs LQR | zero velocity reference | "
                f"torque clamp {limit:g} N m (0 = unlimited)"
            ),
        )
        save_figure(fig, args.plot)
        print(f"Saved {args.plot}; logs and metrics: {args.output_dir}")
        success = all(result["status"] == "completed" for result in results)
        if args.show:
            plt.show()
        plt.close(fig)
        return 0 if success else 1
    except (
        OSError, ValueError, KeyError, subprocess.CalledProcessError,
    ) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
