"""Independent metric checks and end-to-end simulator/plot regression."""

import argparse
import pathlib
import subprocess
import sys
import tempfile
import unittest

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from animate import create_animation  # noqa: E402
from compare import run_comparison, settling_time, summarize  # noqa: E402
from plots import plot_signals, read_log, save_figure  # noqa: E402

ROOT = pathlib.Path(__file__).resolve().parents[1]
SIM = ROOT / "build/minirobi_sim"
CONFIG = ROOT / "config/robot.cfg"


def samples(t):
    data = np.zeros(len(t), dtype=[
        (name, float)
        for name in ("t", "x", "x_dot", "theta", "theta_dot", "tau")
    ])
    data["t"] = t
    return data


class MetricTests(unittest.TestCase):
    def test_settling_uses_last_excursion_and_event_origin(self):
        t = np.arange(0, 4.5, 0.5)
        signal = np.array([3, 0, 0, 0.02, 0.01, 0, 0, 0, 0])
        self.assertEqual(settling_time(t, signal, 1, 0.01), 1)
        self.assertEqual(settling_time(t, signal, 2.5, 0.01), 0)

    def test_unsettled_and_short_tail(self):
        t = np.arange(0, 2.25, 0.25)
        self.assertIsNone(settling_time(t, np.ones(len(t)), 0, 0.01))
        signal = np.zeros(len(t))
        signal[-2] = 1
        self.assertIsNone(settling_time(t, signal, 0, 0.01))
        self.assertIsNone(settling_time(t, signal * 0, 2, 0.01))

    def test_metrics_use_held_torque_and_signed_offset(self):
        data = samples([0, 0.5, 1, 1.5, 2])
        data["tau"] = [2, -4, 2, -4, 100]
        data["x_dot"] = [0, -0.3, 0.2, 0, 0]
        data["x"][-1] = -0.25
        params = dict(control_rate_hz=2, t_end=2, torque_limit=100)
        result = summarize(params, data)
        self.assertEqual(result["status"], "completed")
        self.assertAlmostEqual(result["rms_torque_nm"], np.sqrt(10))
        self.assertEqual(result["peak_torque_nm"], 100)
        self.assertEqual(result["velocity_overshoot_m_s"], 0.3)
        self.assertEqual(result["final_position_m"], -0.25)
        self.assertEqual(result["saturation_percent"], 0)
        self.assertEqual(result["velocity_settling_s"], 1.5)

    def test_clamp_duration_and_push_tick(self):
        data = samples([0, 0.5, 1, 1.5, 2])
        data["tau"] = [0.08, -0.08, 0, 0, 0]
        data["theta"][2] = 0.02
        params = dict(
            control_rate_hz=2, t_end=2, torque_limit=0.08,
            push_time=0.9, push_theta_dot=1,
        )
        result = summarize(params, data)
        self.assertEqual(result["saturation_percent"], 50)
        self.assertEqual(result["lean_settling_s"], 0.5)
        params.update(push_time_2=1.4, push_theta_dot_2=0.2)
        self.assertEqual(summarize(params, data)["lean_settling_s"], 0)

    def test_failed_or_truncated_runs_never_claim_settling(self):
        params = dict(control_rate_hz=2, t_end=2, torque_limit=0.1)
        for failure in ("fell", "incomplete", "torque limit exceeded"):
            with self.subTest(failure=failure):
                data = samples([0, 0.5, 1, 1.5, 2])
                if failure == "fell":
                    data["theta"][-1] = 1.6
                elif failure == "incomplete":
                    data = data[:-1]
                else:
                    data["tau"][0] = 0.2
                result = summarize(params, data)
                self.assertEqual(result["status"], failure)
                self.assertIsNone(result["lean_settling_s"])
                self.assertIsNone(result["velocity_settling_s"])

    def test_missing_control_ticks_are_incomplete(self):
        data = samples([0, 0.5, 1.5, 2])
        result = summarize(data=data, params=dict(
            control_rate_hz=2, t_end=2,
        ))
        self.assertEqual(result["status"], "incomplete")


class LogTests(unittest.TestCase):
    def test_single_sample_and_invalid_logs(self):
        header = "# wheel_radius = 0.024\nt,x,x_dot,theta,theta_dot,tau\n"
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "log.csv"
            path.write_text(header + "0,0,0,0.1,0,0.05\n")
            params, data = read_log(path)
            self.assertEqual(params["wheel_radius"], 0.024)
            self.assertEqual(data.shape, (1,))
            path.write_text(header + "0,0,0,nan,0,0.05\n")
            with self.assertRaisesRegex(ValueError, "nonfinite theta"):
                read_log(path)
            path.write_text(header + "0,0,0,0,0,0\n0,0,0,0,0,0\n")
            with self.assertRaisesRegex(ValueError, "timestamps"):
                read_log(path)
            path.write_text("t,x\n0,0\n")
            with self.assertRaisesRegex(ValueError, "simulator CSV"):
                read_log(path)
            path.write_text(
                "t,x,x_dot,theta,theta_dot,tau,v_ref\n0,0,0,0,0,0,nan\n",
            )
            with self.assertRaisesRegex(ValueError, "nonfinite v_ref"):
                read_log(path)


class IntegrationTests(unittest.TestCase):
    def test_identical_scenarios_metrics_and_rendering(self):
        source = CONFIG.read_text()
        with tempfile.TemporaryDirectory() as tmp:
            tmp = pathlib.Path(tmp)
            config = tmp / "input.cfg"
            config.write_text(
                source + "\nvelocity_ref = 0.2\n"
                "velocity_ref_2 = -0.2\nvelocity_ref_time_2 = 4\n",
            )
            original = config.read_text()
            runs = run_comparison(SIM, config, tmp / "logs")
            self.assertEqual(config.read_text(), original)
            cascade, lqr = [run[1] for run in runs]
            self.assertEqual(cascade["controller"], 2)
            self.assertEqual(lqr["controller"], 3)
            for key, value in cascade.items():
                if key != "controller":
                    self.assertEqual(value, lqr[key], key)
            self.assertEqual(lqr["velocity_ref"], 0)
            self.assertEqual(lqr["velocity_ref_2"], 0)
            np.testing.assert_array_equal(runs[0][2]["t"], runs[1][2]["t"])
            for _, params, data in runs:
                result = summarize(params, data)
                self.assertEqual(result["status"], "completed")
                self.assertIsNotNone(result["lean_settling_s"])
                self.assertIsNotNone(result["velocity_settling_s"])
                self.assertLessEqual(result["peak_torque_nm"], 0.294001)
                self.assertLess(abs(data["theta"][-1]), 1e-3)
            self.assertLess(abs(runs[1][2]["x"][-1]), 0.01)

            fig, _ = plot_signals(runs, fields=("theta", "x_dot", "x", "tau"),
                                  columns=2)
            save_figure(fig, tmp / "comparison.png")
            self.assertGreater((tmp / "comparison.png").stat().st_size, 1000)
            plt.close(fig)

            # Render the dashboard and compact replay at low FPS to keep
            # this regression small while exercising the GIF writer.
            for compact in (False, True):
                fig, anim = create_animation(
                    runs[1][1], runs[1][2], fps=1, speed=12,
                    show_plots=not compact,
                )
                path = tmp / f"replay-{compact}.gif"
                anim.save(path, writer="pillow", fps=1)
                self.assertGreater(path.stat().st_size, 1000)
                plt.close(fig)

            # At very slow playback, repeat samples instead of speeding up
            # to the logger's sampling rate. Include the final sample.
            fig, anim = create_animation(
                runs[1][1], runs[1][2][:3], fps=10, speed=0.01,
                show_plots=False,
            )
            frames = list(anim.new_frame_seq())
            self.assertGreater(len(frames), len(set(frames)))
            self.assertEqual(frames[-1], 2)
            fig.canvas.draw()
            plt.close(fig)

    def test_tracking_csv_overrides_and_reference_plots(self):
        original = CONFIG.read_text()
        with tempfile.TemporaryDirectory() as tmp:
            tmp = pathlib.Path(tmp)
            log = tmp / "tracking.csv"
            subprocess.run([
                str(SIM), str(CONFIG), str(log), "controller=3",
                "velocity_ref=0.3", "velocity_ref_time=2",
                "velocity_ref_stop_time=6",
            ], check=True)
            self.assertEqual(CONFIG.read_text(), original)
            params, data = read_log(log)
            self.assertEqual(data.dtype.names, (
                "t", "x", "x_dot", "theta", "theta_dot", "tau",
                "v_cmd", "v_ref", "x_ref",
            ))
            self.assertAlmostEqual(params["velocity_ref"], 0.3)
            command = np.where((data["t"] >= 2) & (data["t"] < 6), 0.3, 0)
            np.testing.assert_allclose(data["v_cmd"], command)
            np.testing.assert_allclose(
                data["x_ref"][1:] - data["x_ref"][:-1],
                data["v_ref"][:-1] / params["control_rate_hz"],
                atol=2e-7, rtol=0,
            )
            torque = -(
                params["lqr_kx"] * (data["x"] - data["x_ref"])
                + params["lqr_kv"] * (data["x_dot"] - data["v_ref"])
                + params["lqr_ktheta"] * data["theta"]
                + params["lqr_komega"] * data["theta_dot"]
            )
            np.testing.assert_allclose(
                data["tau"], np.clip(torque, -params["torque_limit"],
                                     params["torque_limit"]), atol=1e-6,
            )
            self.assertAlmostEqual(data["x_ref"][-1], 1.2, places=4)
            self.assertLess(abs(data["x"][-1] - data["x_ref"][-1]), 0.01)
            fig, axes = plot_signals([("LQR", params, data)])
            self.assertIn("LQR reference", [
                line.get_label() for line in axes[0].lines
            ])
            self.assertIn("LQR command", [
                line.get_label() for line in axes[1].lines
            ])
            save_figure(fig, tmp / "tracking.png")
            plt.close(fig)
            for override in ("invalid", "velocity_ref=nan", "velocity_ref=2x"):
                result = subprocess.run([
                    str(SIM), str(CONFIG), str(log), "controller=3", override,
                ], capture_output=True, text=True)
                self.assertNotEqual(result.returncode, 0)

    def test_failure_cli_saves_evidence_and_returns_nonzero(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = pathlib.Path(tmp)
            result = subprocess.run([
                sys.executable, str(ROOT / "viz/compare.py"),
                "--sim", str(SIM), "--config", str(CONFIG),
                "--torque-limit", "0.001", "--output-dir", str(tmp),
                "--plot", str(tmp / "fallen.png"),
            ], capture_output=True, text=True)
            self.assertEqual(result.returncode, 1, result.stderr)
            self.assertIn("fell", (tmp / "metrics.md").read_text())
            self.assertTrue((tmp / "fallen.png").exists())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument("--sim", type=pathlib.Path, default=SIM)
    parser.add_argument("--config", type=pathlib.Path, default=CONFIG)
    args, remaining = parser.parse_known_args()
    SIM, CONFIG = args.sim, args.config
    unittest.main(argv=[sys.argv[0], *remaining])
