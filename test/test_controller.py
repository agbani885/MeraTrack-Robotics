"""Core checks run with Python's standard library; no ROS installation needed."""

import math
import unittest

from mera_burger.controller import ControllerConfig, compute_control
from mera_burger.reference import ReferenceConfig, ReferenceState, reference_at


class ControllerTests(unittest.TestCase):
    def test_body_error_and_feedback_signs(self):
        ref = ReferenceState(-1.0, 1.0, math.pi / 2.0, 0.0, 0.0)
        result = compute_control((0.0, 0.0, math.pi / 2.0), ref)
        self.assertAlmostEqual(result.e1, 1.0)
        self.assertAlmostEqual(result.e2, 1.0)
        self.assertGreater(result.raw_v, 0.0)
        self.assertGreater(result.raw_omega, 0.0)
        mirrored = compute_control(
            (0.0, 0.0, 0.0), ReferenceState(-1.0, -1.0, 0.0, 0.0, 0.0)
        )
        self.assertLess(mirrored.raw_v, 0.0)
        self.assertLess(mirrored.raw_omega, 0.0)

    def test_heading_wrap_and_zero_lateral_error(self):
        result = compute_control(
            (0.0, 0.0, math.pi - 0.01),
            ReferenceState(0.0, 0.0, -math.pi + 0.01, 0.0, 0.0),
        )
        self.assertAlmostEqual(result.e3, 0.02)
        self.assertAlmostEqual(result.sigma2, 0.02)
        self.assertTrue(math.isfinite(result.omega))

    def test_exact_reference_feedforward(self):
        ref = reference_at(4.0)
        result = compute_control((ref.x, ref.y, ref.theta), ref)
        self.assertAlmostEqual(result.v, ref.v)
        self.assertAlmostEqual(result.omega, ref.omega)
        self.assertFalse(result.saturated)

    def test_coupled_limits_preserve_curvature(self):
        cfg = ControllerConfig(v_limit=0.1, omega_limit=0.3)
        result = compute_control(
            (0.0, 0.0, 0.0), ReferenceState(1.0, 1.0, 1.0, 1.0, 2.0), cfg
        )
        self.assertTrue(result.saturated)
        self.assertLessEqual(abs(result.omega), cfg.omega_limit + 1e-12)
        for sign in (-1, 1):
            wheel = result.v + sign * cfg.wheel_track * result.omega / 2.0
            self.assertLessEqual(abs(wheel), cfg.v_limit + 1e-12)
        self.assertAlmostEqual(result.v * result.raw_omega,
                               result.omega * result.raw_v)

    def test_reject_bad_parameters_and_input(self):
        for field in ("rho1", "rho2", "delta1", "delta2", "beta",
                      "v_limit", "omega_limit", "wheel_track"):
            for bad in (0.0, -1.0, math.nan, math.inf):
                with self.subTest(field=field, bad=bad), self.assertRaises(ValueError):
                    ControllerConfig(**{field: bad})
        with self.assertRaises(ValueError):
            ControllerConfig(delta1=1.0)
        with self.assertRaises(ValueError):
            compute_control((math.nan, 0.0, 0.0), reference_at(0.0))


class ReferenceTests(unittest.TestCase):
    def test_initial_position_and_tangent(self):
        for trajectory in ("circle", "lemniscate"):
            cfg = ReferenceConfig(trajectory=trajectory, origin_x=1.3,
                                  origin_y=-0.7, heading=1.1)
            ref = reference_at(0.0, cfg)
            self.assertAlmostEqual(ref.x, cfg.origin_x)
            self.assertAlmostEqual(ref.y, cfg.origin_y)
            self.assertAlmostEqual(ref.theta, cfg.heading)
            self.assertGreater(ref.v, 0.0)

    def test_analytic_reference_matches_kinematic_derivatives(self):
        h = 1e-4
        for trajectory in ("circle", "lemniscate"):
            cfg = ReferenceConfig(trajectory=trajectory, heading=0.8)
            for t in (0.5, 4.2, 13.0, 25.0, 45.0):
                with self.subTest(trajectory=trajectory, t=t):
                    before = reference_at(t - h, cfg)
                    ref = reference_at(t, cfg)
                    after = reference_at(t + h, cfg)
                    self.assertAlmostEqual((after.x - before.x) / (2 * h),
                                           ref.v * math.cos(ref.theta), places=8)
                    self.assertAlmostEqual((after.y - before.y) / (2 * h),
                                           ref.v * math.sin(ref.theta), places=8)
                    dtheta = math.atan2(math.sin(after.theta - before.theta),
                                       math.cos(after.theta - before.theta))
                    self.assertAlmostEqual(dtheta / (2 * h), ref.omega, places=7)

    def test_reject_bad_reference_parameters(self):
        for kwargs in ({"trajectory": "square"}, {"radius": 0.0},
                       {"angular_rate": -1.0}, {"heading": math.inf}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                ReferenceConfig(**kwargs)
        for t in (-1.0, math.nan, math.inf):
            with self.subTest(t=t), self.assertRaises(ValueError):
                reference_at(t)


if __name__ == "__main__":
    unittest.main()
