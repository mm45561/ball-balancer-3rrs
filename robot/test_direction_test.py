"""Direction test logic, no hardware. Run: python3 -m unittest -v"""
import unittest

from direction_test import BASELINE_S, HOLD_S, RAMP_S, Sequence, arm_side

DT = 1 / 56


def run(position_at):
    sequence = Sequence(1498, 20)
    pulses, t, reason = [], 0.0, None
    for _ in range(2000):
        pulse, finished, why = sequence.step(t, position_at(t), DT)
        reason = why or reason
        pulses.append(pulse)
        if finished:
            return pulses, t, reason
        t += DT
    raise AssertionError("never finished")


class SequenceTest(unittest.TestCase):
    def test_full_hold_stays_in_range_and_ends_at_centre(self):
        pulses, t, reason = run(lambda t: (0.0, 0.0))
        self.assertEqual(max(pulses), 1518)
        self.assertEqual(min(pulses), 1498)
        self.assertEqual(pulses[-1], 1498)
        self.assertEqual(reason, "held for the full time")
        self.assertAlmostEqual(t, BASELINE_S + RAMP_S + HOLD_S + RAMP_S, delta=0.1)

    def test_no_jumps(self):
        pulses, _, _ = run(lambda t: (0.0, 0.0))
        for before, after in zip(pulses, pulses[1:]):
            self.assertLessEqual(abs(after - before), 20 * DT / RAMP_S + 1e-6)

    def test_returns_early_when_ball_runs(self):
        pulses, t, reason = run(lambda t: (0.0, 0.0) if t < 2 else ((t - 2) * 100, 0.0))
        self.assertIn("moved", reason)
        self.assertLess(t, BASELINE_S + RAMP_S + HOLD_S)
        self.assertEqual(pulses[-1], 1498)

    def test_returns_early_without_a_jump_when_ball_lost_during_ramp(self):
        pulses, t, reason = run(lambda t: (0.0, 0.0) if t < 1.5 else None)
        self.assertEqual(reason, "ball lost")
        self.assertLess(max(pulses), 1518)
        for before, after in zip(pulses, pulses[1:]):
            self.assertLessEqual(abs(after - before), 20 * DT / RAMP_S + 1e-6)


class VerdictTest(unittest.TestCase):
    ARM = (-0.866, 0.5)

    def test_towards(self):
        self.assertIn("direction -1", arm_side(*self.ARM, (0, 0), (-17.3, 10))[3])

    def test_away(self):
        self.assertIn("direction +1", arm_side(*self.ARM, (0, 0), (17.3, -10))[3])

    def test_sideways_is_inconclusive(self):
        self.assertIn("inconclusive", arm_side(*self.ARM, (0, 0), (10, 17.3))[3])

    def test_small_move_is_inconclusive(self):
        self.assertIn("inconclusive", arm_side(*self.ARM, (0, 0), (-2, 1))[3])


if __name__ == "__main__":
    unittest.main()
