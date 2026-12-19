"""Roll test fit checks with a simulated ball. Run: python3 -m unittest -v"""
import math
import unittest

from roll_test import FULL_ACCEL_SOLID, fit_roll
from sim_ball import SimBall

DT = 1 / 56


def recording(roll_deg, pitch_deg, hold_s=1.0, seconds=4.0, noise_mm=0.3):
    """A ball held still at the centre, then released on a tilted plate that doesn't react."""
    ball = SimBall(0.0, 0.0, delay_s=0.0, noise_mm=noise_mm, servo_tau_s=0.0)
    ball.roll, ball.pitch = roll_deg, pitch_deg
    rows = []
    for tick in range(round(hold_s / DT)):
        rows.append((tick * DT, ball.random.gauss(0, noise_mm), ball.random.gauss(0, noise_mm)))
    for tick in range(round((seconds - hold_s) / DT)):
        ball.step(roll_deg, pitch_deg, DT)
        x, y = ball.measure()
        rows.append((hold_s + tick * DT, x, y))
    return rows


class RollFitTest(unittest.TestCase):
    def check(self, roll_deg, pitch_deg):
        result = fit_roll(recording(roll_deg, pitch_deg))
        self.assertTrue(result["moved"])
        self.assertNotIn("too_short", result)
        roll = math.degrees(math.asin(-result["accel_right"] / FULL_ACCEL_SOLID))
        pitch = math.degrees(math.asin(-result["accel_front"] / FULL_ACCEL_SOLID))
        self.assertAlmostEqual(roll, roll_deg, delta=0.2)
        self.assertAlmostEqual(pitch, pitch_deg, delta=0.2)

    def test_recovers_small_tilts(self):
        self.check(1.0, 0.0)
        self.check(0.0, -1.0)
        self.check(-0.7, 0.7)

    def test_recovers_large_tilt(self):
        self.check(-2.0, 2.0)

    def test_ball_rolls_away_from_the_high_side(self):
        result = fit_roll(recording(1.0, 0.0))
        self.assertLess(result["accel_right"], 0)

    def test_level_plate_reports_no_roll(self):
        self.assertFalse(fit_roll(recording(0.0, 0.0))["moved"])

    def test_too_few_frames(self):
        self.assertIsNone(fit_roll([(0.0, 0.0, 0.0)] * 3))


if __name__ == "__main__":
    unittest.main()
