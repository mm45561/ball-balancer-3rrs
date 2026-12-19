"""Trim tool tests against a simulated bus. Run: python3 -m unittest -v"""
import os
import shutil
import tempfile
import unittest

from fake_bus import FakeBus
from servo_driver import LimitError, ServoController, load_config
from servo_test import sweep
from servo_trim import read_pulse_us, save_neutral, step


TEST_CONFIG = """# Hard ceiling comment that must survive a save
pca9685: {bus: 1, address: 0x40, frequency_hz: 50}
safety:
  max_offset_us: 111
  max_trim_us: 111
servos:
  4: {neutral_us: 1500, min_us: 1444, max_us: 1556}
  5: {neutral_us: 1500, min_us: 1444, max_us: 1556}
  6: {neutral_us: 1500, min_us: 1444, max_us: 1556}
"""


def no_sleep(seconds):
    pass


class HoldOthersTest(unittest.TestCase):
    def run_sweep(self, hold_others):
        config = {"pca9685": {"bus": 1, "address": 0x40, "frequency_hz": 50},
                  "servos": {channel: {"neutral_us": 1498, "min_us": 1442, "max_us": 1554}
                             for channel in (4, 5, 6)}}
        bus = FakeBus()
        controller = ServoController(config, bus, sleep=no_sleep, log=lambda m: None)
        sweep(controller, 4, 1442, 1554, 20, no_sleep, 5, hold_others)
        return bus

    def blocks(self, bus, channel):
        return [value for register, value in bus.writes
                if register == 0x06 + 4 * channel and isinstance(value, list)]

    def test_others_get_one_neutral_pulse_and_never_move(self):
        bus = self.run_sweep(True)
        for channel in (5, 6):
            self.assertEqual(len(self.blocks(bus, channel)), 1)
            self.assertEqual(bus.off_counts(channel), 307)

    def test_others_held_before_the_sweep_starts(self):
        bus = self.run_sweep(True)
        registers = [register for register, value in bus.writes if isinstance(value, list)]
        self.assertEqual(registers[:3], [0x06 + 4 * 5, 0x06 + 4 * 6, 0x06 + 4 * 4])

    def test_without_flag_others_stay_off(self):
        bus = self.run_sweep(False)
        for channel in (5, 6):
            self.assertEqual(self.blocks(bus, channel), [])


class TrimTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.mkdtemp()
        self.path = os.path.join(self.directory, "config.yaml")
        with open(self.path, "w") as f:
            f.write(TEST_CONFIG)
        self.config = load_config(self.path)
        self.bus = FakeBus()
        controller = ServoController(self.config, self.bus, sleep=no_sleep, log=lambda m: None)
        controller.start()
        controller.center(4)

    def tearDown(self):
        shutil.rmtree(self.directory)

    def controller(self):
        return ServoController(self.config, self.bus, sleep=no_sleep, log=lambda m: None)

    def test_step_moves_about_one_degree(self):
        before = read_pulse_us(self.controller(), 4)
        after = step(self.config, self.bus, 4, 1, 1, False, no_sleep)
        self.assertEqual(after, before + 11)
        self.assertLessEqual(abs(read_pulse_us(self.controller(), 4) - after), 3)

    def test_step_touches_only_its_channel(self):
        self.bus.writes.clear()
        step(self.config, self.bus, 4, 1, 1, False, no_sleep)
        registers = {register for register, _ in self.bus.writes}
        self.assertEqual(registers, {0x06 + 4 * 4})

    def test_rods_off_stops_at_ten_degrees(self):
        with self.assertRaises(LimitError):
            for _ in range(30):
                step(self.config, self.bus, 4, 1, 5, False, no_sleep)
        self.assertLessEqual(read_pulse_us(self.controller(), 4), 1611)

    def test_rods_on_stops_at_saved_limits(self):
        with self.assertRaises(LimitError):
            for _ in range(30):
                step(self.config, self.bus, 4, 1, 1, True, no_sleep)
        self.assertLessEqual(read_pulse_us(self.controller(), 4), 1556)

    def test_refused_step_sends_nothing(self):
        self.bus.writes.clear()
        with self.assertRaises(LimitError):
            step(self.config, self.bus, 4, 1, 6, True, no_sleep)
        self.assertEqual(self.bus.writes, [])

    def test_channel_that_is_off_refused(self):
        with self.assertRaises(RuntimeError):
            step(self.config, self.bus, 5, 1, 1, False, no_sleep)

    def test_sleeping_chip_refused(self):
        self.controller().release()
        with self.assertRaises(RuntimeError):
            step(self.config, self.bus, 4, 1, 1, False, no_sleep)

    def test_save_moves_limits_with_neutral_and_keeps_others(self):
        self.assertEqual(save_neutral(self.path, self.config, 4, 1533), (1477, 1589))
        saved = load_config(self.path)
        self.assertEqual(saved["servos"][4],
                         {"neutral_us": 1533, "min_us": 1477, "max_us": 1589})
        self.assertEqual(saved["servos"][5], self.config["servos"][5])
        self.assertEqual(saved["safety"], self.config["safety"])
        with open(self.path) as f:
            self.assertIn("# Hard ceiling", f.read())

    def test_save_past_trim_ceiling_refused_and_file_unchanged(self):
        with open(self.path) as f:
            before = f.read()
        with self.assertRaises(LimitError):
            save_neutral(self.path, self.config, 4, 1612)
        with open(self.path) as f:
            self.assertEqual(f.read(), before)
        self.assertEqual(os.listdir(self.directory), ["config.yaml"])


if __name__ == "__main__":
    unittest.main()
