"""Small PCA9685 servo driver on smbus2, with per-channel pulse limits."""
import math
import time

import yaml

MODE1 = 0x00
MODE2 = 0x01
LED0_ON_L = 0x06
ALL_LED_OFF_H = 0xFD
PRESCALE = 0xFE

MODE1_ALLCALL = 0x01
MODE1_SLEEP = 0x10
MODE1_AUTO_INCREMENT = 0x20
MODE2_OUTDRV = 0x04
FULL_OFF = 0x10

OSCILLATOR_HZ = 25_000_000
RAMP_STEP_S = 0.02
ABSOLUTE_MIN_US = 500
ABSOLUTE_MAX_US = 2500
SERVO_CENTER_US = 1500


class LimitError(ValueError):
    """A command was outside the saved limits for a channel."""


def load_config(path="config.yaml"):
    with open(path) as f:
        config = yaml.safe_load(f)
    max_offset_us = config["safety"]["max_offset_us"]
    max_trim_us = config["safety"]["max_trim_us"]
    for channel, servo in config["servos"].items():
        if abs(servo["neutral_us"] - SERVO_CENTER_US) > max_trim_us:
            raise LimitError(f"channel {channel}: neutral is more than {max_trim_us} us "
                             f"from {SERVO_CENTER_US} us: {servo}")
        if not (ABSOLUTE_MIN_US <= servo["min_us"] <= servo["neutral_us"]
                <= servo["max_us"] <= ABSOLUTE_MAX_US):
            raise LimitError(f"channel {channel}: bad limits in config: {servo}")
        if (servo["neutral_us"] - servo["min_us"] > max_offset_us
                or servo["max_us"] - servo["neutral_us"] > max_offset_us):
            raise LimitError(f"channel {channel}: limits are wider than neutral "
                             f"+/- {max_offset_us} us: {servo}")
    return config


class ServoController:
    """Drives the configured channels. Outputs stay off until commanded."""

    def __init__(self, config, bus, sleep=time.sleep, log=print):
        self.address = config["pca9685"]["address"]
        self.servos = config["servos"]
        self.bus = bus
        self.sleep = sleep
        self.log = log
        self.prescale = round(
            OSCILLATOR_HZ / (4096 * config["pca9685"]["frequency_hz"])) - 1
        self.period_us = (self.prescale + 1) * 4096 / OSCILLATOR_HZ * 1e6
        self.position = {channel: None for channel in self.servos}

    def start(self):
        """Set the PWM frequency while asleep, with every output off, then wake."""
        asleep = MODE1_ALLCALL | MODE1_SLEEP | MODE1_AUTO_INCREMENT
        self.bus.write_byte_data(self.address, MODE1, asleep)
        self.bus.write_byte_data(self.address, ALL_LED_OFF_H, FULL_OFF)
        self.bus.write_byte_data(self.address, PRESCALE, self.prescale)
        self.bus.write_byte_data(self.address, MODE2, MODE2_OUTDRV)
        self.bus.write_byte_data(self.address, MODE1,
                                 MODE1_ALLCALL | MODE1_AUTO_INCREMENT)
        self.sleep(0.001)

    def check(self, channel, pulse_us):
        servo = self.servos.get(channel)
        if servo is None:
            raise LimitError(f"channel {channel} is not configured")
        if not servo["min_us"] <= pulse_us <= servo["max_us"]:
            raise LimitError(
                f"channel {channel}: {pulse_us:.0f} us is outside "
                f"{servo['min_us']}-{servo['max_us']} us")

    def clamp(self, channel, pulse_us):
        servo = self.servos[channel]
        return min(max(pulse_us, servo["min_us"]), servo["max_us"])

    def set_pulse(self, channel, pulse_us):
        self.check(channel, pulse_us)
        counts = round(pulse_us * 4096 / self.period_us)
        self.bus.write_i2c_block_data(
            self.address, LED0_ON_L + 4 * channel,
            [0, 0, counts & 0xFF, counts >> 8])
        self.position[channel] = pulse_us

    def center(self, channel):
        """Send neutral. A servo jumps here from wherever it is, so this can't ramp."""
        self.set_pulse(channel, self.servos[channel]["neutral_us"])

    def ramp_to(self, channel, target_us, rate_us_per_s):
        self.check(channel, target_us)
        start_us = self.position[channel]
        if start_us is None:
            raise RuntimeError(f"channel {channel} must be centred before ramping")
        # A position read back from the chip is rounded and can sit just past a limit.
        start_us = self.clamp(channel, start_us)
        steps = max(1, math.ceil(
            abs(target_us - start_us) / rate_us_per_s / RAMP_STEP_S))
        for step in range(1, steps + 1):
            self.set_pulse(channel, start_us + (target_us - start_us) * step / steps)
            self.sleep(RAMP_STEP_S)

    def release(self):
        """Turn every output off and sleep the chip. Tries both steps regardless."""
        for register, value in ((ALL_LED_OFF_H, FULL_OFF),
                                (MODE1, MODE1_ALLCALL | MODE1_SLEEP | MODE1_AUTO_INCREMENT)):
            try:
                self.bus.write_byte_data(self.address, register, value)
            except OSError as exc:
                self.log(f"WARNING: release write failed: {exc}. CUT SERVO POWER.")
        self.position = {channel: None for channel in self.servos}

    def safe_shutdown(self, rate_us_per_s):
        """Return moved channels to neutral, then release. A second Ctrl+C skips the return."""
        try:
            for channel, position in list(self.position.items()):
                neutral_us = self.servos[channel]["neutral_us"]
                if position is not None and position != neutral_us:
                    self.log(f"Returning channel {channel} to {neutral_us} us")
                    self.ramp_to(channel, neutral_us, rate_us_per_s)
        except (KeyboardInterrupt, Exception) as exc:
            self.log(f"Return to neutral skipped ({type(exc).__name__}), releasing now")
        finally:
            self.release()
            self.log("Outputs off, PCA9685 asleep")
