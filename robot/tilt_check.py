#!/usr/bin/env python3
"""Tilt the plate up towards each side in turn, slowly, with a hold on each side.

    python3 tilt_check.py --dry-run     simulate, no hardware
    python3 tilt_check.py --tilt 1      MOVES all three servos

Order: BACK, LEFT, RIGHT, FRONT. The signal stays on at centre after a clean run.
Ctrl+C, a dropped SSH session or any error returns slowly to centre, then turns outputs off.
"""
import argparse
import math
import signal
import sys
import time

from kinematics import DirectionUnknown, tilt_to_pulses
from servo_driver import ServoController, load_config

# Unit tilt (roll, pitch) that raises each side. LEFT and RIGHT point along arms 5 and 6.
SIDES = (("BACK", 0.0, -1.0), ("LEFT", -0.866, 0.5), ("RIGHT", 0.866, 0.5), ("FRONT", 0.0, 1.0))
MAX_TILT_DEG = 2
MOVE_S = 2
HOLD_S = 6
LEVEL_S = 4
TICK_S = 0.02
RETURN_RATE_US_PER_S = 20


def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def say(message):
    print(f"{time.strftime('%H:%M:%S')} {message}", flush=True)


def move_all(controller, targets, seconds, sleep):
    """Move every channel together in a straight line to its target."""
    # A position read back from the chip is rounded and can sit just past a limit.
    starts = {channel: controller.clamp(channel, pulse_us)
              for channel, pulse_us in controller.position.items()}
    ticks = max(1, math.ceil(seconds / TICK_S))
    for tick in range(1, ticks + 1):
        for channel, target_us in targets.items():
            controller.set_pulse(channel, starts[channel] + (target_us - starts[channel]) * tick / ticks)
        sleep(TICK_S)


def tilt_check(controller, config, tilt_deg, sleep, assumed_direction=None):
    level = {channel: servo["neutral_us"] for channel, servo in controller.servos.items()}
    controller.start()
    for channel in controller.servos:
        controller.center(channel)
        sleep(1)
    say(f"LEVEL, holding {LEVEL_S} s")
    sleep(LEVEL_S)

    for name, roll, pitch in SIDES:
        pulses = tilt_to_pulses(config, roll * tilt_deg, pitch * tilt_deg, assumed_direction)
        targets = {channel: controller.clamp(channel, pulse_us) for channel, pulse_us in pulses.items()}
        say(f">>> {name} side going UP ({MOVE_S} s)")
        move_all(controller, targets, MOVE_S, sleep)
        say(f"    {name} side UP, holding {HOLD_S} s. "
            + " ".join(f"ch{channel}={pulse_us:.0f}" for channel, pulse_us in targets.items()))
        sleep(HOLD_S)
        say(f"    {name}: returning to level ({MOVE_S} s)")
        move_all(controller, level, MOVE_S, sleep)
        say(f"    LEVEL, holding {LEVEL_S} s")
        sleep(LEVEL_S)
    say("FINISHED: plate level, signal LEFT ON at centre")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--tilt", type=float, default=1, help=f"degrees, up to {MAX_TILT_DEG}")
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--dry-run", action="store_true", help="simulate, no hardware")
    args = parser.parse_args()

    if not 0 < args.tilt <= MAX_TILT_DEG:
        sys.exit(f"--tilt must be above 0 and at most {MAX_TILT_DEG}")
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
        tilt_check(controller, config, args.tilt, sleep, assumed_direction)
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
