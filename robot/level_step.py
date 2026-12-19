#!/usr/bin/env python3
"""Level the plate with small tilt steps on all three servos together. The signal must be on.

    python3 level_step.py --pitch 0.5       raise the front by about 0.5 degree (estimate)
    python3 level_step.py --roll -0.5       raise the left by about 0.5 degree (estimate)
    python3 level_step.py save              save the current pulses as the new centres

A step is at most 1 degree and must stay inside the saved limits, or nothing moves. Nothing is
saved until "save". The signal stays on at normal exit. An error turns it off.
"""
import argparse
import sys
import time

from kinematics import tilt_to_pulses
from servo_driver import LimitError, ServoController, load_config
from servo_trim import read_pulse_us, save_neutral
from tilt_check import move_all

MAX_STEP_DEG = 1.0
RATE_US_PER_S = 10


def level_step(config, bus, roll_deg, pitch_deg, sleep):
    """Move by a tilt step. Returns {channel: pulse_us}, or raises LimitError with nothing sent."""
    controller = ServoController(config, bus, sleep=sleep)
    current = {channel: read_pulse_us(controller, channel) for channel in controller.servos}
    pulses = tilt_to_pulses(config, roll_deg, pitch_deg)
    targets = {channel: current[channel] + pulses[channel] - config["servos"][channel]["neutral_us"]
               for channel in current}
    for channel, target_us in targets.items():
        controller.check(channel, target_us)
    controller.position.update(current)
    largest_us = max(abs(targets[channel] - current[channel]) for channel in current)
    move_all(controller, targets, max(0.5, largest_us / RATE_US_PER_S), sleep)
    return targets


def save_all(path, config, bus):
    """Save the pulses now on the chip as the new centres. Returns {channel: (neutral, min, max)}."""
    controller = ServoController(config, bus)
    saved = {}
    for channel in controller.servos:
        neutral_us = read_pulse_us(controller, channel)
        low_us, high_us = save_neutral(path, load_config(path), channel, neutral_us)
        saved[channel] = (neutral_us, low_us, high_us)
    return saved


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("action", nargs="?", choices=("save",))
    parser.add_argument("--roll", type=float, default=0.0)
    parser.add_argument("--pitch", type=float, default=0.0)
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    if abs(args.roll) > MAX_STEP_DEG or abs(args.pitch) > MAX_STEP_DEG:
        sys.exit(f"--roll and --pitch must be at most {MAX_STEP_DEG} degree")
    config = load_config(args.config)

    from smbus2 import SMBus
    bus = SMBus(config["pca9685"]["bus"])
    try:
        if args.action == "save":
            for channel, (neutral_us, low_us, high_us) in save_all(args.config, config, bus).items():
                print(f"Channel {channel}: saved neutral {neutral_us} us, limits {low_us}-{high_us} us")
            print("Signal still on.")
        else:
            try:
                targets = level_step(config, bus, args.roll, args.pitch, time.sleep)
            except LimitError as exc:
                print(f"REFUSED, nothing moved: {exc}")
                return 2
            print("Now " + "  ".join(f"ch{channel}={pulse_us:.0f}" for channel, pulse_us in targets.items())
                  + " us. Not saved. Signal still on.")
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
