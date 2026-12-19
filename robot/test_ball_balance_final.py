"""Tests for ball_balance_final.py: no hardware, no camera."""
import math
import unittest

import ball_balance_final as B


class EstimatorTest(unittest.TestCase):
    def test_coasts_through_a_dropout_without_jumping(self):
        est = B.Estimator()
        t = 0.0
        for i in range(20):                       # ball moving at +100 mm/s on a level plate
            est.record_command(t, 0.0, 0.0)
            est.update(t, (i * 100 / 56, 0.0))
            t += 1 / 56
        x_before = est.ex.x
        for _ in range(10):                       # 10 frames lost
            est.record_command(t, 0.0, 0.0)
            est.update(t, None)
            t += 1 / 56
        self.assertAlmostEqual(est.ex.v, 100, delta=15)
        self.assertAlmostEqual(est.ex.x - x_before, 10 * 100 / 56, delta=4)

    def test_prediction_includes_the_commanded_tilt(self):
        est = B.Estimator()
        est.record_command(0.0, 0.0, 0.0)
        est.update(0.0, (0.0, 0.0))
        est.record_command(0.0, 2.0, 0.0)          # positive roll pushes the ball to -x
        x, _, vx, _ = est.predict(0.5, 0.0)
        self.assertLess(vx, 0)
        self.assertLess(x, 0)


class ControllerTest(unittest.TestCase):
    def make(self):
        return B.Controller(0.12, 0.055, 0.12, 10.0, 20.0)

    def test_ball_on_the_right_gets_positive_roll(self):
        roll, pitch = self.make().target(20.0, 0.0, 0.0, 0.0, 1 / 56)
        self.assertGreater(roll, 0)
        self.assertAlmostEqual(pitch, 0.0)

    def test_soft_limit_never_exceeds_the_cap(self):
        roll, pitch = self.make().target(500.0, -500.0, 900.0, -900.0, 1 / 56)
        self.assertLessEqual(math.hypot(roll, pitch), 10.0)

    def test_slow_ball_off_centre_gets_the_stiction_minimum(self):
        roll, pitch = self.make().target(3.0, 0.0, 0.0, 0.0, 1 / 56)
        self.assertAlmostEqual(math.hypot(roll, pitch), B.STICTION_MIN_DEG, delta=0.01)  # soft limit shaves a little

    def test_no_boost_inside_the_deadband(self):
        roll, pitch = self.make().target(1.0, 0.0, 0.0, 0.0, 1 / 56)
        self.assertLess(math.hypot(roll, pitch), B.STICTION_MIN_DEG)

    def test_integral_only_near_the_centre(self):
        c = self.make()
        for _ in range(100):
            c.target(40.0, 0.0, 0.0, 0.0, 1 / 56)
        self.assertEqual(c.ix, 0.0)

    def test_slew_limit(self):
        c = self.make()
        roll, _ = c.step_towards(10.0, 0.0, 0.1)
        self.assertAlmostEqual(roll, 2.0)


class BalancerTest(unittest.TestCase):
    def test_levels_after_the_recovery_time(self):
        bal = B.Balancer(B.DEFAULTS, 10.0, 20.0)
        t = 0.0
        for _ in range(10):
            bal.step(t, (20.0, 0.0), 1 / 56); t += 1 / 56
        for _ in range(int((B.RECOVER_S + 1.0) * 56)):
            roll, pitch = bal.step(t, None, 1 / 56); t += 1 / 56
        self.assertEqual(bal.state, "level")
        self.assertAlmostEqual(roll, 0.0)
        self.assertAlmostEqual(pitch, 0.0)

    def test_reading_beyond_the_view_counts_as_lost(self):
        bal = B.Balancer(B.DEFAULTS, 10.0, 20.0)
        bal.step(0.0, (B.VIEW_RADIUS_MM + 5, 0.0), 1 / 56)
        self.assertFalse(bal.est.ready())


class SimulationTest(unittest.TestCase):
    def test_hardware_steps_in_simulation_never_fall(self):
        worst = B.sim_suite(B.DEFAULTS, 10.0, 20.0, seeds=(1, 2), verbose=False)
        for name, w in worst.items():
            if not name.startswith("hard"):
                self.assertEqual(w["fell"], 0, name)
                self.assertLess(w["settle_max"], 3.0, name)

    def test_hold_stays_within_3_mm(self):
        m, off, rows = B.simulate(B.DEFAULTS, 10.0, 20.0, 0.0, 0.0, seconds=30, seed=3)
        self.assertFalse(off)
        self.assertLess(max(math.hypot(r[2], r[3]) for r in rows if r[0] > 3), 3.0)


if __name__ == "__main__":
    unittest.main()
