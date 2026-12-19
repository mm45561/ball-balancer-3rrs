"""Tilt ramp logic, no hardware. Run: python3 -m unittest -v"""
import math
import unittest

import yaml

from kinematics import tilt_to_pulses
from servo_driver import ServoController, load_config
from fake_bus import FakeBus
from tilt_ramp import BASELINE_S, BREAK_MM, HOLD_S, MAX_TILT_DEG, RATE_DEG_S, STEADY_S, Ramp, path_bend, pull_pulses, tilt_vector, verdict

DT = 1 / 56


def run(position_at):
    ramp = Ramp(MAX_TILT_DEG)
    tilts, t = [], 0.0
    for _ in range(5000):
        tilt, finished = ramp.step(t, position_at(t), DT)
        tilts.append(tilt)
        if finished:
            return ramp, tilts, t
        t += DT
    raise AssertionError("never finished")


class RampTest(unittest.TestCase):
    def test_full_ramp_stays_in_range_and_ends_level(self):
        ramp, tilts, t = run(lambda t: (0.0, 0.0))
        self.assertAlmostEqual(max(tilts), MAX_TILT_DEG, delta=0.01)
        self.assertEqual(tilts[-1], 0.0)
        self.assertIsNone(ramp.break_tilt)
        self.assertGreater(t, BASELINE_S + MAX_TILT_DEG / RATE_DEG_S + HOLD_S)

    def test_no_jumps(self):
        _, tilts, _ = run(lambda t: (0.0, 0.0))
        for before, after in zip(tilts, tilts[1:]):
            self.assertLessEqual(abs(after - before), 1.0 * DT + 1e-6)

    def test_break_records_tilt_and_returns_without_a_jump(self):
        ramp, tilts, _ = run(lambda t: (0.0, 0.0) if t < 4 else ((t - 4) * 50, 0.0))
        self.assertAlmostEqual(ramp.break_tilt, RATE_DEG_S * (4 + BREAK_MM / 50 - BASELINE_S), delta=0.02)
        self.assertLess(max(tilts), MAX_TILT_DEG)
        for before, after in zip(tilts, tilts[1:]):
            self.assertLessEqual(abs(after - before), 1.0 * DT + 1e-6)

    def test_lost_ball_returns(self):
        ramp, tilts, _ = run(lambda t: (0.0, 0.0) if t < 3 else None)
        self.assertEqual(ramp.reason, "ball lost")
        self.assertEqual(tilts[-1], 0.0)

    def test_ball_never_seen_never_tilts(self):
        ramp, tilts, _ = run(lambda t: None)
        self.assertIn("not seen", ramp.reason)
        self.assertLess(max(tilts), 0.01)


class VerdictTest(unittest.TestCase):
    def test_expected(self):
        self.assertIn("expected way", verdict(30, (0, 0), (17, 10))[3])

    def test_opposite(self):
        self.assertIn("OPPOSITE", verdict(30, (0, 0), (-17, -10))[3])

    def test_sideways(self):
        self.assertIn("sideways", verdict(30, (0, 0), (-10, 17))[3])

    def test_no_break(self):
        self.assertIn("NO BREAKAWAY", verdict(30, (0, 0), (3, 2))[3])


class ShakeTest(unittest.TestCase):
    @staticmethod
    def run_shake(position_at):
        ramp = Ramp(2.6, 0.0, 1.0, 0.4)
        tilts, t = [], 0.0
        while True:
            tilt, finished = ramp.step(t, position_at(t), DT)
            tilts.append(tilt)
            if finished:
                return ramp, tilts
            t += DT

    def test_peak_never_past_three_degrees_and_ends_level(self):
        ramp, tilts = self.run_shake(lambda t: (0.0, 0.0))
        self.assertLessEqual(max(tilts), 3.0 + 1e-9)
        self.assertGreater(max(tilts), 2.95)
        self.assertLess(min(tilts[250:300]), 2.3)
        self.assertEqual(tilts[-1], 0.0)
        self.assertEqual(ramp.reason, "held for the full time")

    def test_no_big_steps(self):
        _, tilts = self.run_shake(lambda t: (0.0, 0.0))
        for before, after in zip(tilts, tilts[1:]):
            self.assertLessEqual(abs(after - before), 0.25)

    def test_returns_as_soon_as_the_ball_rolls(self):
        ramp, tilts = self.run_shake(lambda t: (0.0, 0.0) if t < 4.5 else ((t - 4.5) * 100, 0.0))
        self.assertEqual(ramp.break_mm, 15.0)
        self.assertIn("moved", ramp.reason)
        self.assertIsNotNone(ramp.break_tilt)
        self.assertEqual(tilts[-1], 0.0)
        self.assertLess(len(tilts) * DT, 7)


class StrongShakeTest(unittest.TestCase):
    def test_strong_shake_stays_between_one_and_three_degrees_and_ends_level(self):
        ramp = Ramp(2.0, 0.0, 1.0, 1.0)
        t, tilts = 0.0, []
        while True:
            tilt, finished = ramp.step(t, (0.0, 0.0), DT)
            tilts.append((t, tilt))
            if finished:
                break
            t += DT
        shaking = [v for s, v in tilts if 3.05 < s < 5.95]
        self.assertLessEqual(max(shaking), 3.0 + 1e-9)
        self.assertGreater(max(shaking), 2.95)
        self.assertGreaterEqual(min(shaking), 1.0 - 1e-9)
        self.assertLess(min(shaking), 1.05)
        self.assertEqual(tilts[-1][1], 0.0)
        for (_, before), (_, after) in zip(tilts, tilts[1:]):
            self.assertLessEqual(abs(after - before), 0.5)


class StrongestShakeTest(unittest.TestCase):
    def test_strongest_shake_stays_between_zero_and_three_degrees(self):
        ramp = Ramp(1.5, 0.0, 1.0, 1.5)
        t, tilts = 0.0, []
        while True:
            tilt, finished = ramp.step(t, (0.0, 0.0), DT)
            tilts.append(tilt)
            if finished:
                break
            t += DT
        self.assertLessEqual(max(tilts), 3.0 + 1e-9)
        self.assertGreaterEqual(min(tilts), -1e-9)
        self.assertEqual(tilts[-1], 0.0)
        for before, after in zip(tilts, tilts[1:]):
            self.assertLessEqual(abs(after - before), 0.75)


class PullPulsesTest(unittest.TestCase):
    SERVOS = {channel: {"neutral_us": 1498} for channel in (4, 5, 6)}
    TARGETS = {4: 1554, 5: 1442, 6: 1554}

    def test_ends(self):
        self.assertEqual(pull_pulses(self.SERVOS, self.TARGETS, 0.0), {4: 1498, 5: 1498, 6: 1498})
        self.assertEqual(pull_pulses(self.SERVOS, self.TARGETS, 3.0), self.TARGETS)

    def test_inside_saved_limits_all_the_way(self):
        controller = ServoController(load_config("config.yaml"), FakeBus(), sleep=lambda s: None, log=lambda m: None)
        for step in range(31):
            for channel, pulse in pull_pulses(self.SERVOS, self.TARGETS, step / 10).items():
                controller.check(channel, pulse)


class SteadyTest(unittest.TestCase):
    @staticmethod
    def run_steady(position_at):
        ramp = Ramp(1.5, 0.0, 1.0, 1.5, 2.5)
        tilts, t = [], 0.0
        while True:
            tilt, finished = ramp.step(t, position_at(t), DT)
            tilts.append((t, tilt))
            if finished:
                return ramp, tilts
            t += DT

    def test_stops_shaking_and_holds_steady_once_free_then_ends_level(self):
        ramp, tilts = self.run_steady(lambda t: (0.0, 0.0) if t < 3.2 else ((t - 3.2) * 40, 0.0))
        self.assertIsNotNone(ramp.freed_at)
        after = [v for s, v in tilts if ramp.freed_at + 0.6 < s < ramp.freed_at + STEADY_S - 0.05]
        self.assertTrue(after and all(v == 2.5 for v in after))
        self.assertIn("steady", ramp.reason)
        self.assertEqual(tilts[-1][1], 0.0)
        self.assertLessEqual(max(v for _, v in tilts), 3.0 + 1e-9)
        for (_, before), (_, now) in zip(tilts, tilts[1:]):
            self.assertLessEqual(abs(now - before), 0.75)

    def test_lost_ball_returns(self):
        ramp, tilts = self.run_steady(lambda t: (0.0, 0.0) if t < 3.2 else ((t - 3.2) * 40, 0.0) if t < 3.8 else None)
        self.assertEqual(ramp.reason, "ball lost")
        self.assertEqual(tilts[-1][1], 0.0)

    def test_never_freed_ends_after_the_shake(self):
        ramp, tilts = self.run_steady(lambda t: (0.0, 0.0))
        self.assertIsNone(ramp.freed_at)
        self.assertEqual(ramp.reason, "held for the full time")


class NoBallHoldTest(unittest.TestCase):
    def test_fixed_position_holds_the_tilt_for_the_full_time(self):
        ramp = Ramp(2.6, 20.0, 1.0)
        t, tilts = 0.0, []
        while True:
            tilt, finished = ramp.step(t, (0.0, 0.0), DT)
            tilts.append((t, tilt))
            if finished:
                break
            t += DT
        self.assertTrue(all(v == 2.6 for s, v in tilts if 3.7 < s < 23.5))
        self.assertEqual(tilts[-1][1], 0.0)
        for (_, before), (_, after) in zip(tilts, tilts[1:]):
            self.assertLessEqual(abs(after - before), 1.0 * DT + 1e-6)


class NudgeHoldTest(unittest.TestCase):
    def test_stays_tilted_when_the_ball_moves(self):
        ramp = Ramp(1.5, 10.0)
        t, tilts = 0.0, []
        while True:
            moved = 0.0 if t < 9 else (t - 9) * 100
            tilt, finished = ramp.step(t, (moved, 0.0), DT)
            tilts.append((t, tilt))
            if finished:
                break
            t += DT
        self.assertIsNotNone(ramp.break_tilt)
        self.assertEqual(ramp.reason, "held for the full time")
        self.assertAlmostEqual(max(v for _, v in tilts), 1.5, delta=0.01)
        self.assertTrue(all(v == 1.5 for s, v in tilts if 9 < s < 17))
        self.assertEqual(tilts[-1][1], 0.0)

    def test_lost_ball_returns_during_hold(self):
        ramp = Ramp(1.5, 10.0)
        t = 0.0
        while True:
            position = (0.0, 0.0) if t < 10 else None
            _, finished = ramp.step(t, position, DT)
            if finished:
                break
            t += DT
        self.assertEqual(ramp.reason, "ball lost")


class PathBendTest(unittest.TestCase):
    @staticmethod
    def path(along_accel, heading=270.0):
        """A ball nudged across the slope at 100 mm/s, with noise-free bending along it."""
        h = math.radians(heading)
        ux, uy = math.cos(h), math.sin(h)
        rows = [(i * DT, 0.0, 0.0) for i in range(50)]
        for i in range(30):
            s = i * DT
            along, across = 0.5 * along_accel * s * s, 100 * s
            rows.append((50 * DT + s, along * ux - across * uy, along * uy + across * ux))
        return rows

    def test_downhill(self):
        result = path_bend(self.path(180), 270, 1.5)
        self.assertAlmostEqual(result[0], 180, delta=3)
        self.assertAlmostEqual(result[1], 0, delta=3)
        self.assertIn("DOWNHILL", result[4])

    def test_uphill(self):
        self.assertIn("UPHILL", path_bend(self.path(-180), 270, 1.5)[4])

    def test_straight_path_is_not_a_verdict(self):
        self.assertIn("not shown", path_bend(self.path(0), 270, 1.5)[4])

    def test_still_ball_gives_none(self):
        self.assertIsNone(path_bend([(i * DT, 0.0, 0.0) for i in range(100)], 270, 1.5))


class VectorTest(unittest.TestCase):
    def setUp(self):
        self.config = load_config("config.yaml")

    def test_slopes_down_towards_heading(self):
        roll, pitch = tilt_vector(0, 1)
        self.assertLess(roll, 0)      # right side lower, ball rolls right
        self.assertAlmostEqual(pitch, 0)

    def test_towards_an_arm_moves_that_arms_pulse_most(self):
        # direction 1: a longer pulse raises that side, so lowering it shortens the pulse.
        # direction -1 (measured Nov 5, filmed): a longer pulse lowers that side.
        for heading, channel in ((30, 6), (150, 5), (270, 4)):
            pulses = tilt_to_pulses(self.config, *tilt_vector(heading, 2))
            direction = self.config["kinematics"]["arms"][channel]["direction"]
            pick = min if direction == 1 else max
            self.assertEqual(pick(pulses, key=pulses.get), channel)

    def test_full_tilt_inside_saved_limits_in_every_direction(self):
        controller = ServoController(self.config, FakeBus(), sleep=lambda s: None, log=lambda m: None)
        for heading in range(0, 360, 5):
            for channel, pulse in tilt_to_pulses(self.config, *tilt_vector(heading, MAX_TILT_DEG)).items():
                controller.check(channel, pulse)

    def test_shake_peak_inside_saved_limits_towards_each_arm(self):
        controller = ServoController(self.config, FakeBus(), sleep=lambda s: None, log=lambda m: None)
        for heading in (30, 150, 270):
            for tilt in (2.2, 3.0):
                for channel, pulse in tilt_to_pulses(self.config, *tilt_vector(heading, tilt)).items():
                    controller.check(channel, pulse)


if __name__ == "__main__":
    unittest.main()
