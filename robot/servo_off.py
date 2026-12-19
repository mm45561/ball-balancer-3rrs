#!/usr/bin/env python3
"""Turn every PCA9685 output off and put the chip to sleep. Sends no pulses."""
import argparse

from servo_driver import ServoController, load_config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--dry-run", action="store_true", help="simulate, no hardware")
    args = parser.parse_args()

    config = load_config(args.config)
    if args.dry_run:
        from fake_bus import FakeBus
        bus = FakeBus()
        print("DRY RUN: simulated bus, no hardware")
    else:
        from smbus2 import SMBus
        bus = SMBus(config["pca9685"]["bus"])
    try:
        ServoController(config, bus).release()
    finally:
        bus.close()
    print("Outputs off, PCA9685 asleep")


if __name__ == "__main__":
    main()
