"""Unit tests for BipedLab."""

import math
import unittest

from bipedlab import default_humanoid_config, generate_walk_cycle, leg_fk_2d, leg_ik_2d, pd_step_sim, validate_config
from bipedlab.config import JointSpec


class TestBipedLab(unittest.TestCase):
    def test_default_config_is_valid_and_catches_collisions(self):
        cfg = default_humanoid_config()
        self.assertEqual(len(cfg), 12)
        self.assertEqual(validate_config(cfg), [])
        dup = list(cfg) + [JointSpec("dup", 1, "can0", 9.0, -1.0, 1.0, 10.0, 20.0, 1.0, 0.0)]
        self.assertTrue(any("collision" in e for e in validate_config(dup)))

    def test_fk_ik_roundtrip(self):
        for tx, tz in ((0.0, -0.42), (0.08, -0.38), (-0.07, -0.39)):
            hip, knee = leg_ik_2d(tx, tz)
            fx, fz = leg_fk_2d(hip, knee)
            self.assertTrue(math.isclose(tx, fx, abs_tol=1e-6))
            self.assertTrue(math.isclose(tz, fz, abs_tol=1e-6))

    def test_ik_rejects_unreachable_target(self):
        with self.assertRaises(ValueError):
            leg_ik_2d(0.0, -0.9)

    def test_gait_cycle_and_pd_sim(self):
        frames = generate_walk_cycle(steps=24)
        self.assertEqual(len(frames), 24)
        knee = [j for j in default_humanoid_config() if j.name == "left_knee_pitch"][0]
        res = pd_step_sim(knee, target_rad=0.7, duration_s=0.8)
        self.assertLess(res["steady_error_rad"], 0.05)
        self.assertGreater(res["peak_torque_nm"], 0.0)


if __name__ == "__main__":
    unittest.main()
