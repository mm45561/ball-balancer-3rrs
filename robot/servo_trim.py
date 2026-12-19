#!/usr/bin/env python3
"""Trim one servo's neutral in small steps. Run servo_center.py first and keep the signal on.

    python3 servo_trim.py 4 up [steps]       raise the pulse by about 1 degree per step (max 5)
    python3 servo_trim.py 4 down [steps]     lower the pulse by about 1 degree per step (max 5)
    python3 servo_trim.py 4 done             save the current pulse as neutral, limits follow it

Rods off: a step can go up to safety.max_trim_us from the 1500 us servo centre.
With --rods-on: a step must also stay inside the saved min_us / max_us.
Nothing is saved until "done". The signal stays on at normal exit. An error turns it off.
"""
import argparse
import copy
import os
import re
import sys
import tempfile
import time

from servo_driver import (LED0_ON_L, FULL_OFF, MODE1, MODE1_SLEEP, PRESCALE, SERVO_CENTER_US,
                          LimitError, ServoController, load_config)

STEP_US = 11           # about 1 degree at 11.11 us per degree
STEP_RATE_US_PER_S = 20
MAX_STEPS = 5


def read_pulse_us(controller, channel):
    """Read the pulse the chip is sending now. Refuses if the channel isn't running."""
    address = controller.address
    if controller.bus.read_byte_data(address, MODE1) & MODE1_SLEEP:
        raise RuntimeError("PCA9685 is asleep. Run servo_center.py first")
    if controller.bus.read_byte_data(address, PRESCALE) != controller.prescale:
        raise RuntimeError("PCA9685 frequency is wrong. Run servo_center.py first")
    base = LED0_ON_L + 4 * channel
    off_low = controller.bus.read_byte_data(address, base + 2)
    off_high = controller.bus.read_byte_data(address, base + 3)
    if off_high & FULL_OFF:
        raise RuntimeError(f"channel {channel} is off. Run servo_center.py first")
    return round((off_low | (off_high & 0x0F) << 8) * controller.period_us / 4096)


def trim_limits(config, channel, rods_on):
    """Return a config whose limits are the range a trim step may use."""
    trimmed = copy.deepcopy(config)
    if not rods_on:
        max_trim_us = config["safety"]["max_trim_us"]
        trimmed["servos"][channel]["min_us"] = SERVO_CENTER_US - max_trim_us
        trimmed["servos"][channel]["max_us"] = SERVO_CENTER_US + max_trim_us
    return trimmed


def step(config, bus, channel, direction, steps, rods_on, sleep):
    """Move by whole steps. Returns the new pulse, or raises LimitError with nothing sent."""
    controller = ServoController(trim_limits(config, channel, rods_on), bus, sleep=sleep)
    current_us = read_pulse_us(controller, channel)
    target_us = current_us + direction * steps * STEP_US
    controller.check(channel, target_us)
    controller.position[channel] = current_us
    controller.ramp_to(channel, target_us, STEP_RATE_US_PER_S)
    return target_us


def save_neutral(path, config, channel, neutral_us):
    """Save neutral with limits at the same offsets as now. load_config re-checks the result."""
    servo = config["servos"][channel]
    low_us = neutral_us - (servo["neutral_us"] - servo["min_us"])
    high_us = neutral_us + (servo["max_us"] - servo["neutral_us"])
    with open(path) as f:
        text = f.read()
    line = f"  {channel}: {{neutral_us: {neutral_us}, min_us: {low_us}, max_us: {high_us}}}"
    text, count = re.subn(rf"^  {channel}: \{{.*\}}$", line, text, flags=re.MULTILINE)
    if count != 1:
        raise RuntimeError(f"channel {channel} line not found in {path}")

    directory = os.path.dirname(os.path.abspath(path))
    with tempfile.NamedTemporaryFile("w", dir=directory, suffix=".yaml", delete=False) as f:
        f.write(text)
    try:
        load_config(f.name)
        os.replace(f.name, path)
    finally:
        if os.path.exists(f.name):
            os.unlink(f.name)
    return low_us, high_us


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("channel", type=int)
    parser.add_argument("action", choices=("up", "down", "done"))
    parser.add_argument("steps", type=int, nargs="?", default=1)
    parser.add_argument("--rods-on", action="store_true")
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    config = load_config(args.config)
    if args.channel not in config["servos"]:
        sys.exit(f"Channel {args.channel} is not in {args.config}")
    if not 1 <= args.steps <= MAX_STEPS:
        sys.exit(f"steps must be between 1 and {MAX_STEPS}")

    from smbus2 import SMBus
    bus = SMBus(config["pca9685"]["bus"])
    try:
        if args.action == "done":
            controller = ServoController(config, bus)
            neutral_us = read_pulse_us(controller, args.channel)
            low_us, high_us = save_neutral(args.config, config, args.channel, neutral_us)
            print(f"Channel {args.channel}: saved neutral {neutral_us} us, "
                  f"limits {low_us}-{high_us} us. Signal still on.")
        else:
            direction = 1 if args.action == "up" else -1
            try:
                pulse_us = step(config, bus, args.channel, direction, args.steps,
                                args.rods_on, time.sleep)
            except LimitError as exc:
                print(f"REFUSED, nothing moved: {exc}")
                return 2
            print(f"Channel {args.channel}: now {pulse_us} us, "
                  f"{(pulse_us - SERVO_CENTER_US) / 11.11:+.1f} degrees from servo centre. "
                  "Not saved. Signal still on.")
    except KeyboardInterrupt:
        print("\nInterrupted, turning outputs off")
        ServoController(config, bus).release()
        return 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}. Turning outputs off")
        ServoController(config, bus).release()
        return 1
    finally:
        bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
