"""Level step tests on a simulated bus. Run: python3 -m unittest -v"""
import os
import shutil
import tempfile
import unittest

from fake_bus import FakeBus
from level_step import level_step, save_all
from servo_driver import LimitError, ServoController, load_config
from servo_trim import read_pulse_us
from tilt_check import move_all

TEST_CONFIG = """# Hard ceiling comment that must survive a save
pca9685: {bus: 1, address: 0x40, frequency_hz: 50}
safety:
  max_offset_us: 111
  max_trim_us: 111
servos:
  4: {neutral_us: 1498, min_us: 1442, max_us: 1554}
  5: {neutral_us: 1498, min_us: 1442, max_us: 1554}
  6: {neutral_us: 1498, min_us: 1442, max_us: 1554}
kinematics:
  geometry: {shaft_radius_mm: 40.0, arm_mm: 45.0, link_mm: 74.0, plate_radius_mm: 71.39, home_arm_deg: 23.13, plate_height_mm: 91.0}
  us_per_servo_deg: 11.11
  arms:
    4: {x: 0.0, y: -1.0, direction: 1}
    5: {x: -0.866, y: 0.5, direction: 1}
    6: {x: 0.866, y: 0.5, direction: 1}
"""


def no_sleep(seconds):
    pass


class LevelStepTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.mkdtemp()
        self.path = os.path.join(self.directory, "config.yaml")
        with open(self.path, "w") as f:
            f.write(TEST_CONFIG)
        self.config = load_config(self.path)
        self.bus = FakeBus()
        controller = ServoController(self.config, self.bus, sleep=no_sleep, log=lambda m: None)
        controller.start()
        for channel in (4, 5, 6):
            controller.center(channel)

    def tearDown(self):
        shutil.rmtree(self.directory)

    def pulses(self):
        controller = ServoController(self.config, self.bus)
        return {channel: read_pulse_us(controller, channel) for channel in (4, 5, 6)}

    def test_front_up_lowers_back_and_raises_others(self):
        before = self.pulses()
        level_step(self.config, self.bus, 0.0, 1.0, no_sleep)
        after = self.pulses()
        self.assertLess(after[4], before[4])
        self.assertGreater(after[5], before[5])
        self.assertAlmostEqual(after[5], after[6], delta=1)

    def test_steps_add_up(self):
        before = self.pulses()
        for _ in range(2):
            level_step(self.config, self.bus, 0.0, 1.0, no_sleep)
        self.assertAlmostEqual(self.pulses()[4], before[4] - 36, delta=6)

    def test_refused_step_sends_nothing(self):
        controller = ServoController(self.config, self.bus, sleep=no_sleep, log=lambda m: None)
        controller.position[4] = 1498
        controller.set_pulse(4, 1443)
        self.bus.writes.clear()
        with self.assertRaises(LimitError):
            level_step(self.config, self.bus, 0.0, 1.0, no_sleep)
        self.assertEqual(self.bus.writes, [])

    def test_rounded_read_back_just_past_a_limit_can_still_move(self):
        controller = ServoController(self.config, self.bus, sleep=no_sleep, log=lambda m: None)
        controller.position[5] = 1498
        controller.set_pulse(5, 1442)
        self.assertLess(read_pulse_us(ServoController(self.config, self.bus), 5), 1442)
        controller.position[5] = read_pulse_us(controller, 5)
        controller.ramp_to(5, 1498, 20)
        self.assertEqual(controller.position[5], 1498)
        controller.position[5] = 1498
        controller.set_pulse(5, 1442)
        controller.position.update({4: 1498, 5: read_pulse_us(controller, 5), 6: 1498})
        move_all(controller, {4: 1498, 5: 1498, 6: 1498}, 1.0, no_sleep)
        self.assertEqual(controller.position[5], 1498)

    def test_save_moves_all_centres_and_limits(self):
        level_step(self.config, self.bus, 0.0, 1.0, no_sleep)
        expected = self.pulses()
        save_all(self.path, self.config, self.bus)
        saved = load_config(self.path)
        for channel in (4, 5, 6):
            servo = saved["servos"][channel]
            self.assertEqual(servo["neutral_us"], expected[channel])
            self.assertEqual(servo["max_us"] - servo["neutral_us"], 56)
            self.assertEqual(servo["neutral_us"] - servo["min_us"], 56)
        with open(self.path) as f:
            self.assertIn("# Hard ceiling", f.read())


if __name__ == "__main__":
    unittest.main()
