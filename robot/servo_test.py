#!/usr/bin/env python3
"""Sweep one servo slowly: neutral, low, high, neutral, then release.

    python3 servo_test.py 5 --dry-run     simulate, no hardware
    python3 servo_test.py 5               MOVES channel 5 across its saved limits
    python3 servo_test.py 5 --low 1400 --high 1600
"""
import argparse
import signal
import sys
import time

from servo_driver import ServoController, load_config


def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def sweep(controller, channel, low_us, high_us, rate, sleep, hold_s=3, hold_others=False, dwell_s=0):
    neutral_us = controller.servos[channel]["neutral_us"]
    for pulse_us in (low_us, high_us):
        controller.check(channel, pulse_us)

    controller.start()
    if hold_others:
        for other in controller.servos:
            if other != channel:
                print(f"Channel {other}: holding at centre", flush=True)
                controller.center(other)
                sleep(1)
    print(f"Channel {channel}: centre at {neutral_us} us, holding {hold_s:g} s", flush=True)
    controller.center(channel)
    sleep(hold_s)
    for label, target_us in (("low", low_us), ("high", high_us), ("neutral", neutral_us)):
        print(f"Channel {channel}: ramp to {label} {target_us} us", flush=True)
        controller.ramp_to(channel, target_us, rate)
        if dwell_s and label != "neutral":
            print(f"Channel {channel}: holding {label} {target_us} us for {dwell_s:g} s", flush=True)
            sleep(dwell_s)
    print(f"Channel {channel}: holding neutral 2 s", flush=True)
    sleep(2)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("channel", type=int)
    parser.add_argument("--low", type=int, help="default: saved min_us")
    parser.add_argument("--high", type=int, help="default: saved max_us")
    parser.add_argument("--hold", type=float, default=3, help="seconds at centre before sweeping")
    parser.add_argument("--keep-on", action="store_true",
                        help="leave the signal on at neutral after a clean run (servo_off.py ends it)")
    parser.add_argument("--dwell", type=float, default=0, help="seconds to hold at low and at high")
    parser.add_argument("--hold-others", action="store_true",
                        help="keep the other servos at centre during the sweep (use with the rods on)")
    parser.add_argument("--rate", type=float, help="ramp speed in us/s, 1-60 (default: from config)")
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--dry-run", action="store_true", help="simulate, no hardware")
    args = parser.parse_args()
    if args.rate is not None and not 1 <= args.rate <= 60:
        sys.exit("--rate must be between 1 and 60 us/s")

    config = load_config(args.config)
    if args.channel not in config["servos"]:
        sys.exit(f"Channel {args.channel} is not in {args.config}")
    servo = config["servos"][args.channel]
    low_us = servo["min_us"] if args.low is None else args.low
    high_us = servo["max_us"] if args.high is None else args.high
    rate = config["servo_test"]["rate_us_per_s"] if args.rate is None else args.rate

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
    exit_code = 0
    try:
        sweep(controller, args.channel, low_us, high_us, rate, sleep, args.hold, args.hold_others,
              args.dwell)
    except KeyboardInterrupt:
        print("\nInterrupted", flush=True)
        exit_code = 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}", flush=True)
        exit_code = 1
    finally:
        if args.keep_on and exit_code == 0:
            print(f"Channel {args.channel}: sweep finished, signal LEFT ON at neutral", flush=True)
        else:
            controller.safe_shutdown(rate)
        bus.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
