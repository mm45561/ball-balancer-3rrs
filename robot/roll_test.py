#!/usr/bin/env python3
"""Use the ball as a level: hold the plate still, let the ball roll, and fit its acceleration.

    python3 roll_test.py                     MOVES the servos back to centre, then holds them still
    python3 roll_test.py --analyse run.csv   fit a saved recording, no hardware

The plate doesn't react to the ball. The signal stays on at normal exit. An error turns it off.
"""
import argparse
import csv
import math
import sys
import time

import numpy as np

FULL_ACCEL_SOLID = 9810 * 5 / 7    # mm/s^2 per unit sin(tilt), solid rolling ball
FULL_ACCEL_HOLLOW = 9810 * 3 / 5   # thin hollow ball
MOVED_MM = 2.0
STILL_FRAMES = 8
STILL_MM = 1.5
FIT_LIMIT_MM = 38
MIN_SAMPLES = 12
MIN_FIT_S = 0.2
RETURN_RATE_US_PER_S = 10


def fit_roll(rows):
    """rows are (time_s, right_mm, front_mm), with only frames where the ball was seen clearly.

    Finds where the ball starts rolling and fits x = x0 + v0 t + a t^2 / 2 on each axis.
    Returns a dict, or None if there isn't enough rolling to fit.
    """
    if len(rows) < MIN_SAMPLES:
        return None
    data = np.array(rows, dtype=float)
    # The roll starts after the last still period, so setting the ball down earlier is ignored.
    last_still = None
    for index in range(len(data) - STILL_FRAMES, -1, -1):
        window = data[index:index + STILL_FRAMES, 1:3]
        if np.ptp(window[:, 0]) < STILL_MM and np.ptp(window[:, 1]) < STILL_MM:
            last_still = index
            break
    if last_still is None:
        return {"moved": True, "too_short": True, "samples": 0}
    start_position = np.median(data[last_still:last_still + STILL_FRAMES, 1:3], axis=0)
    after = data[last_still:]
    distance = np.hypot(*(after[:, 1:3] - start_position).T)
    moved = np.nonzero(distance > MOVED_MM)[0]
    if len(moved) == 0:
        return {"moved": False, "start": start_position.tolist(), "samples": len(rows)}

    first = max(0, moved[0] - 3)
    segment = after[first:]
    radius = np.hypot(segment[:, 1], segment[:, 2])
    outside = np.nonzero(radius > FIT_LIMIT_MM)[0]
    if len(outside):
        segment = segment[:outside[0]]
    gaps = np.nonzero(np.diff(segment[:, 0]) > 0.1)[0] if len(segment) else []
    if len(gaps):
        segment = segment[:gaps[0] + 1]
    if len(segment) < MIN_SAMPLES or segment[-1, 0] - segment[0, 0] < MIN_FIT_S:
        return {"moved": True, "too_short": True, "samples": len(segment)}

    time_s = segment[:, 0] - segment[0, 0]
    right_fit = np.polyfit(time_s, segment[:, 1], 2)
    front_fit = np.polyfit(time_s, segment[:, 2], 2)
    accel_right = 2 * right_fit[0]
    accel_front = 2 * front_fit[0]
    residual = np.sqrt(np.mean((np.polyval(right_fit, time_s) - segment[:, 1]) ** 2
                               + (np.polyval(front_fit, time_s) - segment[:, 2]) ** 2))
    return {
        "moved": True,
        "accel_right": accel_right,
        "accel_front": accel_front,
        "seconds": time_s[-1],
        "samples": len(segment),
        "residual_mm": residual,
        "path_start": segment[0, 1:3].tolist(),
        "path_end": segment[-1, 1:3].tolist(),
    }


def report(result):
    if result is None:
        print("Not enough frames with the ball seen.")
        return
    if not result["moved"]:
        print(f"The ball did not roll: stayed within {MOVED_MM} mm of "
              f"right {result['start'][0]:+.1f}, front {result['start'][1]:+.1f} mm "
              f"({result['samples']} frames). If it was released, the plate is close to level.")
        return
    if result.get("too_short"):
        print(f"The ball moved, but only {result['samples']} usable frames before it left the fit range.")
        return
    accel = math.hypot(result["accel_right"], result["accel_front"])
    print(f"Fit over {result['seconds']:.2f} s, {result['samples']} frames, error {result['residual_mm']:.2f} mm.")
    print(f"Path: right {result['path_start'][0]:+.1f}, front {result['path_start'][1]:+.1f} mm to "
          f"right {result['path_end'][0]:+.1f}, front {result['path_end'][1]:+.1f} mm.")
    print(f"Acceleration: right {result['accel_right']:+.0f}, front {result['accel_front']:+.0f}, "
          f"total {accel:.0f} mm/s^2.")
    print(f"Downhill points {math.degrees(math.atan2(result['accel_front'], result['accel_right'])):.0f} deg "
          "from plate right, towards front.")
    for name, full in (("solid", FULL_ACCEL_SOLID), ("hollow", FULL_ACCEL_HOLLOW)):
        roll = math.degrees(math.asin(max(-1, min(1, -result["accel_right"] / full))))
        pitch = math.degrees(math.asin(max(-1, min(1, -result["accel_front"] / full))))
        print(f"Plate tilt if the ball is {name}: roll {roll:+.2f}, pitch {pitch:+.2f} deg "
              f"(positive means that side, right or front, is high).")


def read_recording(path):
    with open(path) as f:
        return [(float(r["time_s"]), float(r["right_mm"]), float(r["front_mm"]))
                for r in csv.DictReader(f) if r["found"] == "1" and r["edge"] == "0"]


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--analyse", help="fit a saved CSV, no hardware")
    parser.add_argument("--stay", action="store_true", help="don't move the servos first")
    parser.add_argument("--offset", type=int, nargs=2, metavar=("CHANNEL", "US"),
                        help="hold this channel this many us from its centre, the others at centre")
    parser.add_argument("--wait", type=float, default=10, help="seconds from start to recording")
    parser.add_argument("--seconds", type=float, default=6)
    parser.add_argument("--log", default=time.strftime("roll_%Y%m%d_%H%M%S.csv"))
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    if args.analyse:
        report(fit_roll(read_recording(args.analyse)))
        return 0

    from camera import Camera
    from detector import Detector
    from servo_driver import ServoController, load_config
    from servo_trim import read_pulse_us
    from smbus2 import SMBus
    from tilt_check import move_all
    import yaml

    began = time.monotonic()
    config = load_config(args.config)
    with open(args.config) as f:
        settings = yaml.safe_load(f)
    bus = SMBus(config["pca9685"]["bus"])
    controller = ServoController(config, bus)
    detector = Detector(settings["detector"])
    exit_code = 0
    try:
        current = {channel: read_pulse_us(controller, channel) for channel in controller.servos}
        if args.stay:
            print(f"Plate staying where it is: {current}", flush=True)
        else:
            targets = {channel: servo["neutral_us"] for channel, servo in controller.servos.items()}
            if args.offset:
                channel, offset_us = args.offset
                targets[channel] += offset_us
                controller.check(channel, targets[channel])
                print(f"Channel {channel} offset {offset_us:+d} us: target {targets}", flush=True)
            controller.position.update(current)
            largest_us = max(abs(targets[channel] - current[channel]) for channel in current)
            move_all(controller, targets, max(0.5, largest_us / RETURN_RATE_US_PER_S), time.sleep)
            print("Plate in position, holding still.", flush=True)

        with Camera(settings["camera"]) as camera:
            time.sleep(max(1.0, args.wait - (time.monotonic() - began)))
            print(f"RECORDING for {args.seconds:g} s", flush=True)
            with open(args.log, "w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(["time_s", "found", "right_mm", "front_mm", "radius_px", "edge"])
                sequence = 0
                first_ns = None
                started = time.monotonic()
                while time.monotonic() - started < args.seconds:
                    frame, timestamp_ns, sequence = camera.read(sequence)
                    first_ns = timestamp_ns if first_ns is None else first_ns
                    found = detector.detect(frame)
                    writer.writerow([f"{(timestamp_ns - first_ns) / 1e9:.4f}", int(found is not None),
                                     "" if found is None else f"{found.plate_x_mm:.2f}",
                                     "" if found is None else f"{found.plate_y_mm:.2f}",
                                     "" if found is None else f"{found.radius_px:.1f}",
                                     "" if found is None else int(found.touches_frame_edge)])
        print(f"Saved {args.log}", flush=True)
        report(fit_roll(read_recording(args.log)))
        print("Signal LEFT ON.", flush=True)
    except KeyboardInterrupt:
        print("\nInterrupted, turning outputs off", flush=True)
        controller.release()
        exit_code = 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}. Turning outputs off", flush=True)
        controller.release()
        exit_code = 1
    bus.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
