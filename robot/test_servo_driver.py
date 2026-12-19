"""Driver tests against a simulated bus. Run: python3 -m unittest -v"""
import tempfile
import unittest

import yaml

from fake_bus import FakeBus
from servo_driver import (ALL_LED_OFF_H, FULL_OFF, LED0_ON_L, MODE1, MODE1_SLEEP,
                          PRESCALE, LimitError, ServoController, load_config)

RATE = 11.1
CONFIG = {
    "pca9685": {"bus": 1, "address": 0x40, "frequency_hz": 50},
    "servos": {channel: {"neutral_us": 1500, "min_us": 1444, "max_us": 1556}
               for channel in (5, 6, 7)},
}


def make(bus=None, sleep=lambda seconds: None):
    bus = bus or FakeBus()
    return ServoController(CONFIG, bus, sleep=sleep, log=lambda message: None), bus


class ConfigCeilingTest(unittest.TestCase):
    def load(self, min_us, max_us):
        with tempfile.NamedTemporaryFile("w", suffix=".yaml") as f:
            yaml.safe_dump({"safety": {"max_offset_us": 111, "max_trim_us": 111},
                            "servos": {4: {"neutral_us": 1500, "min_us": min_us, "max_us": max_us}}}, f)
            f.flush()
            return load_config(f.name)

    def test_limits_at_ceiling_load(self):
        self.assertEqual(self.load(1389, 1611)["servos"][4]["max_us"], 1611)

    def test_limits_past_ceiling_refused(self):
        for min_us, max_us in ((1388, 1611), (1389, 1612), (1350, 1650)):
            with self.assertRaises(LimitError):
                self.load(min_us, max_us)

    def test_real_config_is_inside_ceiling(self):
        config = load_config("config.yaml")
        self.assertEqual(sorted(config["servos"]), [4, 5, 6])
        for servo in config["servos"].values():
            self.assertLessEqual(servo["max_us"] - servo["neutral_us"], 222)  # ceiling raised to 222 us on Nov 5 at the user's request
            self.assertLessEqual(servo["neutral_us"] - servo["min_us"], 222)  # ceiling raised to 222 us on Nov 5 at the user's request


class ServoDriverTest(unittest.TestCase):
    def test_start_sets_frequency_asleep_with_outputs_off(self):
        controller, bus = make()
        controller.start()
        registers = [register for register, _ in bus.writes]
        self.assertEqual(bus.writes[0][0], MODE1)
        self.assertTrue(bus.writes[0][1] & MODE1_SLEEP)
        self.assertLess(registers.index(ALL_LED_OFF_H), registers.index(PRESCALE))
        self.assertEqual(bus.registers[PRESCALE], 121)
        self.assertFalse(bus.registers[MODE1] & MODE1_SLEEP)
        self.assertEqual(bus.registers[LED0_ON_L + 4 * 5 + 3], FULL_OFF)

    def test_neutral_pulse_counts(self):
        controller, bus = make()
        controller.start()
        controller.center(5)
        self.assertEqual(bus.off_counts(5), 307)

    def test_outside_limits_refused_with_no_write(self):
        controller, bus = make()
        controller.start()
        before = len(bus.writes)
        for pulse_us in (1443, 1557, 500, 2500):
            with self.assertRaises(LimitError):
                controller.set_pulse(5, pulse_us)
        self.assertEqual(len(bus.writes), before)

    def test_unconfigured_channel_refused(self):
        controller, _ = make()
        with self.assertRaises(LimitError):
            controller.set_pulse(4, 1500)

    def test_ramp_needs_known_position(self):
        controller, _ = make()
        controller.start()
        with self.assertRaises(RuntimeError):
            controller.ramp_to(5, 1500, RATE)

    def test_ramp_stays_in_limits_and_touches_one_channel(self):
        controller, bus = make()
        controller.start()
        controller.center(5)
        controller.ramp_to(5, 1444, RATE)
        controller.ramp_to(5, 1556, RATE)
        block_writes = [register for register, value in bus.writes if isinstance(value, list)]
        self.assertEqual(set(block_writes), {LED0_ON_L + 4 * 5})
        self.assertEqual(controller.position[5], 1556)
        self.assertEqual(bus.registers[LED0_ON_L + 4 * 6 + 3], FULL_OFF)

    def test_ramp_rate_is_respected(self):
        sleeps = []
        controller, _ = make(sleep=sleeps.append)
        controller.start()
        controller.center(5)
        sleeps.clear()
        controller.ramp_to(5, 1444, RATE)
        self.assertAlmostEqual(sum(sleeps), 56 / RATE, delta=0.05)

    def test_shutdown_returns_to_neutral_then_releases(self):
        controller, bus = make()
        controller.start()
        controller.center(5)
        controller.ramp_to(5, 1556, RATE)
        controller.safe_shutdown(RATE)
        self.assertEqual(bus.registers[LED0_ON_L + 4 * 5 + 3], FULL_OFF)
        self.assertTrue(bus.registers[MODE1] & MODE1_SLEEP)
        block_values = [value for _, value in bus.writes if isinstance(value, list)]
        self.assertEqual(block_values[-1][2] | block_values[-1][3] << 8, 307)

    def test_second_interrupt_during_return_still_releases(self):
        calls = {"armed": False}

        def sleep(seconds):
            if calls["armed"]:
                raise KeyboardInterrupt

        controller, bus = make(sleep=sleep)
        controller.start()
        controller.center(5)
        controller.ramp_to(5, 1556, RATE)
        calls["armed"] = True
        controller.safe_shutdown(RATE)
        self.assertTrue(bus.registers[MODE1] & MODE1_SLEEP)
        self.assertEqual(bus.registers[LED0_ON_L + 4 * 5 + 3], FULL_OFF)

    def test_i2c_failure_during_shutdown_does_not_raise(self):
        bus = FakeBus()
        controller, _ = make(bus)
        controller.start()
        controller.center(5)
        controller.ramp_to(5, 1556, RATE)
        bus.fail_after = len(bus.writes)
        controller.safe_shutdown(RATE)
        self.assertIsNone(controller.position[5])


if __name__ == "__main__":
    unittest.main()
