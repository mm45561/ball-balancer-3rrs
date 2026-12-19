"""Tilt mapping and circle demo tests on a simulated bus. Run: python3 -m unittest -v"""
import copy
import unittest

from circle_demo import circle, envelope
from fake_bus import FakeBus
from kinematics import DirectionUnknown, tilt_to_pulses
from servo_driver import ServoController

CONFIG = {
    "pca9685": {"bus": 1, "address": 0x40, "frequency_hz": 50},
    "servos": {channel: {"neutral_us": 1498, "min_us": 1442, "max_us": 1554}
               for channel in (4, 5, 6)},
    "kinematics": {
        "gain_servo_deg_per_tilt_deg": 1.0,
        "us_per_servo_deg": 11.11,
        "arms": {4: {"x": 0.0, "y": -1.0, "direction": 1},
                 5: {"x": -0.866, "y": 0.5, "direction": 1},
                 6: {"x": 0.866, "y": 0.5, "direction": 1}},
    },
}


def no_sleep(seconds):
    pass


class TiltMappingTest(unittest.TestCase):
    def test_level_gives_neutrals(self):
        self.assertEqual(tilt_to_pulses(CONFIG, 0, 0), {4: 1498, 5: 1498, 6: 1498})

    def test_front_up_lowers_back_and_raises_left_and_right(self):
        pulses = tilt_to_pulses(CONFIG, 0, 1)
        self.assertAlmostEqual(pulses[4], 1498 - 11.11)
        self.assertAlmostEqual(pulses[5], 1498 + 5.555)
        self.assertAlmostEqual(pulses[6], 1498 + 5.555)

    def test_right_up_raises_right_lowers_left_leaves_back(self):
        pulses = tilt_to_pulses(CONFIG, 1, 0)
        self.assertAlmostEqual(pulses[4], 1498)
        self.assertLess(pulses[5], 1498)
        self.assertGreater(pulses[6], 1498)

    def test_tilt_keeps_mean_height(self):
        pulses = tilt_to_pulses(CONFIG, 0.7, -1.3)
        self.assertAlmostEqual(sum(pulses.values()) / 3, 1498, delta=0.01)

    def test_direction_flips_one_arm_only(self):
        config = copy.deepcopy(CONFIG)
        config["kinematics"]["arms"][4]["direction"] = -1
        pulses = tilt_to_pulses(config, 0, 1)
        self.assertAlmostEqual(pulses[4], 1498 + 11.11)
        self.assertAlmostEqual(pulses[5], 1498 + 5.555)

    def test_unknown_direction_refused(self):
        config = copy.deepcopy(CONFIG)
        config["kinematics"]["arms"][5]["direction"] = None
        with self.assertRaises(DirectionUnknown):
            tilt_to_pulses(config, 0, 0)


class CircleDemoTest(unittest.TestCase):
    def run_circle(self, tilt_deg=1):
        bus = FakeBus()
        controller = ServoController(CONFIG, bus, sleep=no_sleep, log=lambda message: None)
        seen, clamped = circle(controller, CONFIG, tilt_deg, 10, 2, no_sleep)
        return bus, seen, clamped

    def test_envelope_fades_in_and_out(self):
        self.assertEqual(envelope(0, 2), 0)
        self.assertEqual(envelope(0.5, 2), 0.5)
        self.assertEqual(envelope(2, 2), 1)
        self.assertEqual(envelope(4, 2), 0)

    def test_one_degree_stays_small_and_is_not_clamped(self):
        _, seen, clamped = self.run_circle()
        self.assertEqual(clamped, 0)
        for low_us, high_us in seen.values():
            self.assertGreaterEqual(low_us, 1498 - 12)
            self.assertLessEqual(high_us, 1498 + 12)

    def test_large_tilt_is_clamped_to_limits(self):
        bus, seen, clamped = self.run_circle(tilt_deg=8)
        self.assertGreater(clamped, 0)
        for low_us, high_us in seen.values():
            self.assertGreaterEqual(low_us, 1442)
            self.assertLessEqual(high_us, 1554)

    def test_pulse_changes_are_gentle(self):
        bus, _, _ = self.run_circle(tilt_deg=3)
        last = {}
        for register, value in bus.writes:
            if isinstance(value, list):
                counts = value[2] | value[3] << 8
                if register in last:
                    self.assertLessEqual(abs(counts - last[register]), 1)
                last[register] = counts

    def test_finishes_at_neutral_with_signal_on(self):
        bus, _, _ = self.run_circle()
        for channel in (4, 5, 6):
            self.assertEqual(bus.off_counts(channel), 307)


if __name__ == "__main__":
    unittest.main()
