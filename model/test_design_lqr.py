"""Host-side LQR design and configuration regression tests."""

import pathlib
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

import design_lqr
from config import PARAM_KEYS, read_config

CONFIG = pathlib.Path(__file__).resolve().parents[1] / "config/robot.cfg"


class ConfigTests(unittest.TestCase):
    def test_comments_and_overrides(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "robot.cfg"
            path.write_text("# comment\n\nx = 1e-3 # SI\nx = 2\n")
            self.assertEqual(read_config(path), {"x": 2.0})

    def test_invalid_number_reports_location_and_key(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = pathlib.Path(tmp) / "robot.cfg"
            path.write_text("# comment\nlqr_q_x = invalid\n")
            with self.assertRaisesRegex(ValueError, r":2:.*lqr_q_x"):
                read_config(path)


class DesignTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = read_config(CONFIG)
        # Derive once; every design still substitutes its own config values.
        model = design_lqr.derive.derive()
        mocked = patch.object(design_lqr.derive, "derive", return_value=model)
        mocked.start()
        cls.addClassCleanup(mocked.stop)
        cls.nominal = design_lqr.design(cls.cfg)

    def test_symbolic_model_matches_torque_reaction_contract(self):
        m_w, r, I_w, m, l, I, g = [self.cfg[k] for k in PARAM_KEYS]
        a = m_w + I_w / r**2 + m
        b = m * l
        c = I + m * l**2
        D = a * c - b * b
        A = np.array([
            [0, 1, 0, 0], [0, 0, -b * b * g / D, 0],
            [0, 0, 0, 1], [0, 0, a * b * g / D, 0],
        ])
        B = np.array([[0], [(c / r + b) / D], [0], [-(a + b / r) / D]])
        np.testing.assert_allclose(self.nominal["A"], A, atol=1e-12)
        np.testing.assert_allclose(self.nominal["B"], B, atol=1e-12)

    def test_generated_gains_match_config(self):
        design_lqr.check_gains(self.cfg, self.nominal["K"])

    def test_design_changes_invalidate_stored_gains(self):
        for key in ("wheel_radius", "control_rate_hz", "lqr_q_theta"):
            with self.subTest(key=key):
                cfg = dict(self.cfg)
                cfg[key] *= 1.2
                changed = design_lqr.design(cfg)
                with self.assertRaisesRegex(ValueError, "stale"):
                    design_lqr.check_gains(cfg, changed["K"])

    def test_missing_and_nonfinite_design_inputs(self):
        keys = (*PARAM_KEYS, "control_rate_hz", *design_lqr.Q_KEYS, "lqr_r")
        for key in keys:
            for value in (None, float("nan"), float("inf")):
                with self.subTest(key=key, value=value):
                    cfg = dict(self.cfg)
                    if value is None:
                        del cfg[key]
                    else:
                        cfg[key] = value
                    with self.assertRaisesRegex(ValueError, key):
                        design_lqr.design(cfg)

    def test_invalid_physical_parameters_and_costs(self):
        for key in (*PARAM_KEYS, "control_rate_hz", "lqr_r"):
            for value in (0, -1):
                with self.subTest(key=key, value=value):
                    cfg = dict(self.cfg, **{key: value})
                    with self.assertRaisesRegex(ValueError, key):
                        design_lqr.design(cfg)
        for key in design_lqr.Q_KEYS:
            with self.subTest(key=key):
                cfg = dict(self.cfg, **{key: -1})
                with self.assertRaisesRegex(ValueError, key):
                    design_lqr.design(cfg)

    def test_singular_inertia_is_rejected(self):
        cfg = dict(self.cfg, wheel_mass=1e-30, wheel_inertia=1e-30,
                   body_mass=1, body_com_height=1, body_inertia=1e-30)
        with self.assertRaisesRegex(ValueError, "determinant D"):
            design_lqr.design(cfg)

    def test_missing_or_nonfinite_stored_gains(self):
        for key in design_lqr.GAIN_KEYS:
            for value in (None, float("nan"), float("inf")):
                with self.subTest(key=key, value=value):
                    cfg = dict(self.cfg)
                    if value is None:
                        del cfg[key]
                    else:
                        cfg[key] = value
                    with self.assertRaisesRegex(ValueError, key):
                        design_lqr.check_gains(cfg, self.nominal["K"])


if __name__ == "__main__":
    unittest.main()
