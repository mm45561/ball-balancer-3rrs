#!/usr/bin/env python3
"""Find one channel's direction: lengthen its pulse a little and see which way the free ball rolls.

    python3 direction_test.py 4              MOVES channel 4 by +20 us for about 3 s, then back

Every channel must already be at its saved centre, or nothing moves. The pulse ramps up over 1 s, holds
for up to 3 s, then ramps back over 1 s. It returns early if the ball moves RETURN_MM or is lost, to
keep the ball on the plate. Nothing is saved. The signal stays on at the centres at normal exit.
"""
import argparse
import csv
import math
import signal
import sys
import time

RAMP_S = 1.0
BASELINE_S = 1.0
HOLD_S = 3.0
RETURN_MM = 25.0
LOST_S = 0.3
MIN_ROLL_MM = 5.0
CLEAR_ANGLE_DEG = 45.0
CENTRE_TOLERANCE_US = 3


def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


class Sequence:
    """Decides the pulse for each frame: baseline, ramp up, hold, ramp down, done."""

    def __init__(self, neutral_us, offset_us):
        self.neutral_us, self.offset_us = neutral_us, offset_us
        self.start_position = None
        self.return_from = None
        self.lost_for_s = 0.0
        self.seen_at_baseline = []

    def step(self, t, position, dt):
        """t is seconds since the start. Returns (pulse_us, finished, reason or None)."""
        reason = None
        if t < BASELINE_S:
            if position is not None:
                self.seen_at_baseline.append(position)
            return self.neutral_us, False, None
        if self.start_position is None and self.seen_at_baseline:
            middle = len(self.seen_at_baseline) // 2
            self.start_position = (sorted(p[0] for p in self.seen_at_baseline)[middle],
                                   sorted(p[1] for p in self.seen_at_baseline)[middle])
        self.lost_for_s = 0.0 if position is not None else self.lost_for_s + dt
        if self.return_from is None:
            if t >= BASELINE_S + RAMP_S + HOLD_S:
                self.return_from, reason = t, "held for the full time"
            elif self.lost_for_s > LOST_S:
                self.return_from, reason = t, "ball lost"
            elif (position is not None and self.start_position is not None
                  and math.dist(position, self.start_position) > RETURN_MM):
                self.return_from, reason = t, f"ball moved over {RETURN_MM:g} mm"
        rise = min(1.0, (t - BASELINE_S) / RAMP_S)
        if self.return_from is None:
            return self.neutral_us + self.offset_us * rise, False, None
        # Ramp down from wherever the pulse has got to.
        peak = min(1.0, (self.return_from - BASELINE_S) / RAMP_S)
        fall = peak - (t - self.return_from) / RAMP_S
        if fall <= 0:
            return self.neutral_us, True, reason
        return self.neutral_us + self.offset_us * fall, False, reason


def arm_side(arm_x, arm_y, start, end):
    """Returns (moved_mm, downhill_deg, angle from the arm in deg, verdict)."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    moved = math.hypot(dx, dy)
    arm_deg = math.degrees(math.atan2(arm_y, arm_x))
    downhill = math.degrees(math.atan2(dy, dx))
    angle = abs((downhill - arm_deg + 180) % 360 - 180)
    if moved < MIN_ROLL_MM:
        verdict = "NO CLEAR ROLL, inconclusive"
    elif angle < CLEAR_ANGLE_DEG:
        verdict = "TOWARDS the arm: a longer pulse LOWERS this side, direction -1"
    elif angle > 180 - CLEAR_ANGLE_DEG:
        verdict = "AWAY from the arm: a longer pulse RAISES this side, direction +1"
    else:
        verdict = "SIDEWAYS to the arm, inconclusive"
    return moved, downhill % 360, angle, verdict


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("channel", type=int, choices=(4, 5, 6))
    parser.add_argument("--us", type=int, default=20, help="pulse offset, at most 25 us")
    parser.add_argument("--log", help="CSV path (default: stage5/direction_CHANNEL_TIME.csv)")
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()
    if not 0 < args.us <= 25:
        sys.exit("--us must be above 0 and at most 25")

    signal.signal(signal.SIGTERM, raise_interrupt)
    signal.signal(signal.SIGHUP, raise_interrupt)

    import yaml
    from camera import Camera
    from detector import Detector
    from servo_driver import ServoController, load_config
    from servo_trim import read_pulse_us
    from smbus2 import SMBus

    config = load_config(args.config)
    with open(args.config) as f:
        settings = yaml.safe_load(f)
    bus = SMBus(config["pca9685"]["bus"])
    controller = ServoController(config, bus)
    log_path = args.log or time.strftime(f"stage5/direction_{args.channel}_%H%M%S.csv")
    neutral = config["servos"][args.channel]["neutral_us"]
    controller.check(args.channel, neutral + args.us)
    current = {channel: read_pulse_us(controller, channel) for channel in controller.servos}
    print(f"Before: {current}", flush=True)
    for channel, pulse in current.items():
        if abs(pulse - config["servos"][channel]["neutral_us"]) > CENTRE_TOLERANCE_US:
            bus.close()
            sys.exit(f"Channel {channel} is at {pulse} us, not its centre. Nothing moved.")
    controller.position.update(current)

    detector = Detector(settings["detector"])
    sequence = Sequence(neutral, args.us)
    start = end = None
    reason = None
    exit_code = 0
    try:
        with Camera(settings["camera"]) as camera, open(log_path, "w", newline="") as f:
            time.sleep(1)
            writer = csv.writer(f)
            writer.writerow(["time_s", "found", "right_mm", "front_mm", "edge", "pulse_us"])
            _, first_ns, frame_number = camera.read()
            last_ns = first_ns
            finished = False
            while not finished:
                frame, timestamp_ns, frame_number = camera.read(frame_number)
                t = (timestamp_ns - first_ns) / 1e9
                dt = (timestamp_ns - last_ns) / 1e9
                last_ns = timestamp_ns
                found = detector.detect(frame)
                position = None if found is None else (found.plate_x_mm, found.plate_y_mm)
                pulse, finished, why = sequence.step(t, position, dt)
                reason = why or reason
                controller.set_pulse(args.channel, pulse)
                if position is not None and not found.touches_frame_edge and sequence.return_from is None:
                    end = position
                writer.writerow([f"{t:.4f}", int(position is not None),
                                 "" if position is None else f"{position[0]:.2f}",
                                 "" if position is None else f"{position[1]:.2f}",
                                 "" if position is None else int(found.touches_frame_edge), f"{pulse:.1f}"])
        start = sequence.start_position
        controller.set_pulse(args.channel, neutral)
        print(f"Returned because: {reason}. Log: {log_path}", flush=True)
        if start is None or end is None:
            print("Ball not seen well enough to judge.", flush=True)
        else:
            arm = config["kinematics"]["arms"][args.channel]
            moved, downhill, angle, verdict = arm_side(arm["x"], arm["y"], start, end)
            print(f"Ball went right {start[0]:+.1f}, front {start[1]:+.1f} mm to right {end[0]:+.1f}, "
                  f"front {end[1]:+.1f} mm: {moved:.1f} mm, heading {downhill:.0f} deg, "
                  f"{angle:.0f} deg from channel {args.channel}'s arm.", flush=True)
            print(f"Channel {args.channel}: {verdict}", flush=True)
        print("After: " + str({channel: read_pulse_us(controller, channel) for channel in controller.servos})
              + " Nothing saved. Signal LEFT ON.", flush=True)
    except KeyboardInterrupt:
        print("\nInterrupted, returning slowly", flush=True)
        exit_code = 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}", flush=True)
        exit_code = 1
    if exit_code:
        try:
            controller.ramp_to(args.channel, neutral, 20)
        except Exception as exc:
            print(f"ERROR while returning: {type(exc).__name__}: {exc}. Turning outputs off", flush=True)
            controller.release()
    bus.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
