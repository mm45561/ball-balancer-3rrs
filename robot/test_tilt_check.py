"""Tilt check tests on a simulated bus. Run: python3 -m unittest -v"""
import unittest

from fake_bus import FakeBus
from kinematics import tilt_to_pulses
from servo_driver import LED0_ON_L, ServoController
from test_kinematics import CONFIG
from tilt_check import SIDES, tilt_check


def no_sleep(seconds):
    pass


class TiltCheckTest(unittest.TestCase):
    def test_order(self):
        self.assertEqual([side[0] for side in SIDES], ["BACK", "LEFT", "RIGHT", "FRONT"])

    def test_named_arm_is_highest(self):
        highest = {"BACK": 4, "LEFT": 5, "RIGHT": 6}
        for name, roll, pitch in SIDES:
            pulses = tilt_to_pulses(CONFIG, roll, pitch)
            if name in highest:
                self.assertEqual(max(pulses, key=pulses.get), highest[name])
                self.assertAlmostEqual(pulses[highest[name]], 1498 + 1.642 * 11.11, delta=0.1)

    def test_front_lowers_back_arm(self):
        pulses = tilt_to_pulses(CONFIG, *[side[1:] for side in SIDES if side[0] == "FRONT"][0])
        self.assertAlmostEqual(pulses[4], 1498 - 1.619 * 11.11, delta=0.1)
        self.assertGreater(pulses[5], 1498)

    def test_run_stays_small_and_ends_level(self):
        bus = FakeBus()
        controller = ServoController(CONFIG, bus, sleep=no_sleep, log=lambda message: None)
        tilt_check(controller, CONFIG, 1, no_sleep)
        for register, value in bus.writes:
            if isinstance(value, list):
                self.assertIn(register, {LED0_ON_L + 4 * channel for channel in (4, 5, 6)})
                self.assertLessEqual(abs((value[2] | value[3] << 8) - 307), 4)
        for channel in (4, 5, 6):
            self.assertEqual(bus.off_counts(channel), 307)


if __name__ == "__main__":
    unittest.main()
