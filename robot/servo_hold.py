#!/usr/bin/env python3
"""Diagnostic: hold one channel at neutral and LEAVE THE SIGNAL ON at normal exit.

    python3 servo_hold.py 5 --seconds 10 --dry-run     simulate, no hardware
    python3 servo_hold.py 5 --seconds 10               MOVES channel 5 to neutral
    python3 servo_off.py                               turns the signal off afterwards

Ctrl+C, a dropped SSH session or any error still turns the outputs off.
"""
import argparse
import signal
import sys
import time

from servo_driver import ServoController, load_config


def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def hold(controller, channel, seconds, sleep):
    controller.start()
    neutral_us = controller.servos[channel]["neutral_us"]
    print(f"Channel {channel}: signal ON at {neutral_us} us, holding {seconds:g} s", flush=True)
    controller.center(channel)
    sleep(seconds)
    print(f"Channel {channel}: hold finished, signal LEFT ON at {neutral_us} us", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("channel", type=int)
    parser.add_argument("--seconds", type=float, default=10)
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--dry-run", action="store_true", help="simulate, no hardware")
    args = parser.parse_args()

    config = load_config(args.config)
    if args.channel not in config["servos"]:
        sys.exit(f"Channel {args.channel} is not in {args.config}")

    if args.dry_run:
        from fake_bus import FakeBus
        bus, sleep = FakeBus(), lambda seconds: None
        print("DRY RUN: simulated bus, no hardware")
    else:
        from smbus2 import SMBus
        bus, sleep = SMBus(config["pca9685"]["bus"]), time.sleep

    signal.signal(signal.SIGTERM, raise_interrupt)
    signal.signal(signal.SIGHUP, raise_interrupt)

    controller = ServoController(config, bus, sleep=sleep)
    try:
        hold(controller, args.channel, args.seconds, sleep)
    except KeyboardInterrupt:
        print("\nInterrupted, turning outputs off", flush=True)
        controller.release()
        return 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}. Turning outputs off", flush=True)
        controller.release()
        return 1
    finally:
        bus.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
