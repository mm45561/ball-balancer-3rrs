"""PID and closed-loop tests with a simulated ball. Run: python3 -m unittest -v"""
import math
import unittest

from balance import Balancer
from pid import PID
from sim_ball import SimBall

CONTROL = {
    "kp": 0.05, "ki": 0.0, "kd": 0.03,
    "derivative_tau_s": 0.06,
    "integral_limit_deg": 1.0,
    "slew_deg_per_s": 20.0,
    "ball_lost_s": 0.3,
}
DT = 1 / 56


def run_ball(control, start, seconds, max_tilt=2.0, noise_mm=0.3):
    balancer = Balancer(control, max_tilt)
    ball = SimBall(*start, noise_mm=noise_mm)
    peak = 0.0
    for _ in range(round(seconds / DT)):
        roll, pitch = balancer.step(ball.measure(), DT)
        peak = max(peak, abs(roll), abs(pitch))
        ball.step(roll, pitch, DT)
        if ball.fell_off():
            return ball, peak, True
    return ball, peak, False


class PidTest(unittest.TestCase):
    def make(self, **overrides):
        settings = dict(kp=1.0, ki=0.0, kd=0.0, output_limit=2.0, integral_limit=1.0, derivative_tau_s=0.05)
        settings.update(overrides)
        return PID(**settings)

    def test_proportional(self):
        self.assertAlmostEqual(self.make().update(1.0, 0.0, DT), -1.0)

    def test_output_clamped(self):
        self.assertEqual(self.make().update(100.0, 0.0, DT), -2.0)

    def test_first_step_has_no_derivative_kick(self):
        self.assertEqual(self.make(kp=0.0, kd=10.0).update(50.0, 0.0, DT), 0.0)

    def test_setpoint_change_gives_no_derivative_kick(self):
        pid = self.make(kp=0.0, kd=10.0, output_limit=1000)
        pid.update(5.0, 0.0, DT)
        self.assertEqual(pid.update(5.0, 40.0, DT), 0.0)

    def test_derivative_opposes_motion(self):
        pid = self.make(kp=0.0, kd=1.0, output_limit=1000)
        pid.update(0.0, 0.0, DT)
        self.assertLess(pid.update(1.0, 0.0, DT), 0)

    def test_integral_stops_at_limit(self):
        pid = self.make(kp=0.0, ki=10.0, integral_limit=0.5)
        for _ in range(1000):
            pid.update(-1.0, 0.0, DT)
        self.assertAlmostEqual(pid.integral, 0.5)

    def test_integral_does_not_wind_up_while_saturated(self):
        pid = self.make(kp=5.0, ki=1.0, integral_limit=100, output_limit=2.0)
        for _ in range(500):
            self.assertEqual(pid.update(-10.0, 0.0, DT), 2.0)
        self.assertEqual(pid.integral, 0.0)

    def test_reset_clears_state(self):
        pid = self.make(ki=1.0)
        pid.update(1.0, 0.0, DT)
        pid.update(2.0, 0.0, DT)
        pid.reset()
        self.assertEqual((pid.integral, pid.rate, pid.last_measurement), (0.0, 0.0, None))


class BalancerTest(unittest.TestCase):
    def test_side_with_the_ball_goes_up(self):
        for position, expected in (((20.0, 0.0), (1, 0)), ((-20.0, 0.0), (-1, 0)),
                                   ((0.0, 20.0), (0, 1)), ((0.0, -20.0), (0, -1))):
            balancer = Balancer(CONTROL, 2.0)
            for _ in range(20):
                roll, pitch = balancer.step(position, DT)
            self.assertEqual((int(math.copysign(1, roll)) if abs(roll) > 0.01 else 0,
                              int(math.copysign(1, pitch)) if abs(pitch) > 0.01 else 0), expected)

    def test_ball_settles_near_centre(self):
        ball, peak, fell = run_ball(CONTROL, (30.0, -20.0), 12)
        self.assertFalse(fell)
        self.assertLess(math.hypot(ball.x, ball.y), 3.0)
        self.assertLessEqual(peak, 2.0)

    def test_settles_from_the_detectable_range_in_all_directions(self):
        for start in ((35, 0), (-35, 0), (0, 35), (0, -24), (25, 25), (-25, -17)):
            ball, _, fell = run_ball(CONTROL, start, 15)
            self.assertFalse(fell, start)
            self.assertLess(math.hypot(ball.x, ball.y), 3.0, start)

    def test_wrong_sign_drives_the_ball_off(self):
        control = dict(CONTROL, kp=-0.05, kd=-0.03)
        _, _, fell = run_ball(control, (10.0, 5.0), 12)
        self.assertTrue(fell)

    def test_tilt_never_changes_faster_than_slew_limit(self):
        balancer = Balancer(CONTROL, 2.0)
        ball = SimBall(30.0, -20.0, noise_mm=0.5)
        previous = (0.0, 0.0)
        for _ in range(500):
            current = balancer.step(ball.measure(), DT)
            for now, before in zip(current, previous):
                self.assertLessEqual(abs(now - before), 20.0 * DT + 1e-9)
            previous = current
            ball.step(*current, DT)

    def test_short_loss_holds_tilt(self):
        balancer = Balancer(CONTROL, 2.0)
        for _ in range(50):
            held = balancer.step((30.0, 0.0), DT)
        for _ in range(int(0.25 / DT)):
            self.assertEqual(balancer.step(None, DT), held)

    def test_long_loss_returns_to_level_within_slew_limit(self):
        balancer = Balancer(CONTROL, 2.0)
        for _ in range(50):
            balancer.step((40.0, -40.0), DT)
        previous = balancer.roll
        self.assertGreater(previous, 1.0)
        for _ in range(int(0.4 / DT)):
            balancer.step(None, DT)
        self.assertLess(balancer.roll, previous)
        for _ in range(int(1.0 / DT)):
            self.assertLessEqual(abs(balancer.step(None, DT)[0] - balancer.roll), 1e-9)
        self.assertEqual((balancer.roll, balancer.pitch), (0.0, 0.0))

    def test_ball_seen_again_after_long_loss_has_no_kick(self):
        balancer = Balancer(CONTROL, 2.0)
        for _ in range(20):
            balancer.step((0.0, 0.0), DT)
        for _ in range(int(1.0 / DT)):
            balancer.step(None, DT)
        roll, _ = balancer.step((10.0, 0.0), DT)
        self.assertLessEqual(abs(roll), 20.0 * DT + 1e-9)
        self.assertEqual(balancer.pid_x.rate, 0.0)


if __name__ == "__main__":
    unittest.main()
