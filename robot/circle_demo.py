#!/usr/bin/env python3
"""Tilt the plate smoothly in a circle, starting and ending level.

    python3 circle_demo.py --dry-run             simulate, no hardware
    python3 circle_demo.py --tilt 1 --period 10  MOVES all three servos

The tilt fades in over one turn and fades out over one turn. Every pulse is clamped to
the saved limits. The signal stays on at centre after a clean run. Ctrl+C, a dropped SSH
session or any error returns slowly to centre, then turns the outputs off.
"""
import argparse
import math
import signal
import sys
import time

from kinematics import DirectionUnknown, tilt_to_pulses
from servo_driver import ServoController, load_config

TICK_S = 0.02
MAX_TILT_DEG = 3
MIN_PERIOD_S = 5
RETURN_RATE_US_PER_S = 20


def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def envelope(turn, cycles):
    """Scale the tilt: 0 to 1 over the first turn, flat, then 1 to 0 over the last turn."""
    total = cycles + 2
    return min(1.0, min(turn, total - turn))


def circle(controller, config, tilt_deg, period_s, cycles, sleep, assumed_direction=None):
    """Run the demo. Returns {channel: (min_us, max_us)} and the number of clamped pulses."""
    controller.start()
    for channel in controller.servos:
        print(f"Channel {channel}: centre at {controller.servos[channel]['neutral_us']} us", flush=True)
        controller.center(channel)
        sleep(1)
    print("Level, holding 2 s", flush=True)
    sleep(2)

    print(f"Circle: tilt {tilt_deg:g} deg, {period_s:g} s per turn, {cycles} full turns", flush=True)
    seen = {channel: [servo["neutral_us"], servo["neutral_us"]]
            for channel, servo in controller.servos.items()}
    clamped = 0
    ticks = round((cycles + 2) * period_s / TICK_S)
    for tick in range(1, ticks + 1):
        turn = tick * TICK_S / period_s
        tilt = tilt_deg * envelope(turn, cycles)
        angle = 2 * math.pi * turn
        pulses = tilt_to_pulses(config, tilt * math.cos(angle), tilt * math.sin(angle),
                                assumed_direction)
        for channel, pulse_us in pulses.items():
            safe_us = controller.clamp(channel, pulse_us)
            clamped += safe_us != pulse_us
            controller.set_pulse(channel, safe_us)
            seen[channel] = [min(seen[channel][0], safe_us), max(seen[channel][1], safe_us)]
        sleep(TICK_S)

    for channel in controller.servos:
        controller.center(channel)
    return {channel: tuple(values) for channel, values in seen.items()}, clamped


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--tilt", type=float, default=1, help=f"plate tilt in degrees, up to {MAX_TILT_DEG}")
    parser.add_argument("--period", type=float, default=10, help=f"seconds per turn, at least {MIN_PERIOD_S}")
    parser.add_argument("--cycles", type=int, default=2, help="full-size turns, 1 to 10")
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--dry-run", action="store_true", help="simulate, no hardware")
    args = parser.parse_args()

    if not 0 < args.tilt <= MAX_TILT_DEG:
        sys.exit(f"--tilt must be above 0 and at most {MAX_TILT_DEG}")
    if args.period < MIN_PERIOD_S:
        sys.exit(f"--period must be at least {MIN_PERIOD_S}")
    if not 1 <= args.cycles <= 10:
        sys.exit("--cycles must be between 1 and 10")

    config = load_config(args.config)
    assumed_direction = None
    if args.dry_run:
        from fake_bus import FakeBus
        bus, sleep, assumed_direction = FakeBus(), lambda seconds: None, 1
        print("DRY RUN: simulated bus, no hardware, directions assumed +1")
    else:
        try:
            tilt_to_pulses(config, 0, 0)
        except DirectionUnknown as exc:
            sys.exit(f"REFUSED, nothing moved: {exc}")
        from smbus2 import SMBus
        bus, sleep = SMBus(config["pca9685"]["bus"]), time.sleep

    signal.signal(signal.SIGTERM, raise_interrupt)
    signal.signal(signal.SIGHUP, raise_interrupt)

    controller = ServoController(config, bus, sleep=sleep)
    exit_code = 0
    try:
        seen, clamped = circle(controller, config, args.tilt, args.period, args.cycles, sleep,
                               assumed_direction)
        for channel, (low_us, high_us) in seen.items():
            print(f"Channel {channel}: pulses stayed in {low_us:.0f}-{high_us:.0f} us", flush=True)
        print(f"Clamped pulses: {clamped}", flush=True)
        print("Finished level, signal LEFT ON at centre", flush=True)
    except KeyboardInterrupt:
        print("\nInterrupted", flush=True)
        exit_code = 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}", flush=True)
        exit_code = 1
    if exit_code:
        controller.safe_shutdown(RETURN_RATE_US_PER_S)
    bus.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
