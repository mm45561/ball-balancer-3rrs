#!/usr/bin/env python3
"""Tilt the plate slowly with no feedback, to find where a free ball breaks away and which way it goes.

    python3 tilt_ramp.py 30          MOVES all three servos: the plate slopes down towards 30 degrees
    python3 tilt_ramp.py 270 --max-tilt 1.5 --nudge-hold 10
                                     holds the tilt for 10 s while the ball is nudged across the slope, and
                                     reports which way its path bends. Returns when the ball is lost.
    python3 tilt_ramp.py 30 --max-tilt 2.6 --rate 1 --nudge-hold 20 --no-ball
                                     tilts and holds with the ball off, for a phone reading on the plate
    python3 tilt_ramp.py 150 --max-tilt 1.5 --rate 1 --shake 1.5 --steady 2.5
                                     shakes until the ball is free, then holds a steady 2.5 deg and measures
                                     its acceleration. Opposite headings cancel any slope of the plate.
    python3 tilt_ramp.py 150 --max-tilt 1.5 --rate 1 --shake 1.5 --steady 3 --pulses 1554 1442 1554
                                     strongest pull inside the limits: the three pulses aren't balanced about
                                     the centre, so the plate also shifts in height. 3 deg means the full pulses.
    python3 tilt_ramp.py 30 --max-tilt 2.6 --rate 1 --shake 0.4
                                     tilts quickly, then shakes the plate for up to SHAKE_S to free a stuck
                                     ball, with no hands. Returns level fast once the ball rolls.

The heading is the way the ball should roll if config.yaml's directions are right: 30 towards channel 6,
150 towards channel 5, 270 towards channel 4. The tilt grows at RATE_DEG_S up to --max-tilt, holds, then
returns to level. It returns early once the ball has moved BREAK_MM or is lost. Every channel must
already be at its saved centre, or nothing moves. Nothing is saved. The signal stays on at normal exit.
"""
import argparse
import csv
import math
import signal
import sys
import time

BASELINE_S = 1.0
RATE_DEG_S = 0.2
HOLD_S = 1.0
RETURN_RATE_DEG_S = 1.0
BREAK_MM = 8.0        # above the 1-3 mm the reading shifts just from the plate moving
SHAKE_BREAK_MM = 15.0 # a shake wobbles the reading up to about 5 mm, and a longer path shows direction better
LOST_S = 0.3
MATCH_ANGLE_DEG = 60.0
MAX_TILT_DEG = 3.0      # about the saved +/-56 us limits. Each run is still checked against them first.
LIMIT_TILT_DEG = 10.0    # cap for --max-tilt/--steady, Nov 5 at the user request (servo range +/-222 us allows about 11)
SHAKE_S = 3.0
SHAKE_HZ = 4.0
SHAKE_RETURN_RATE_DEG_S = 3.0
STEADY_RATE_DEG_S = 6.0
STEADY_S = 3.0
CENTRE_TOLERANCE_US = 3


def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


class Ramp:
    """Decides the tilt for each frame: baseline, ramp, hold, return, done."""

    def __init__(self, max_tilt_deg, nudge_hold_s=0.0, rate_deg_s=RATE_DEG_S, shake_deg=0.0, steady_deg=0.0):
        self.max_tilt_deg = max_tilt_deg
        self.nudge_hold_s = nudge_hold_s
        self.rate_deg_s = rate_deg_s
        self.shake_deg = shake_deg
        self.steady_deg = steady_deg
        self.freed_at = None
        self.freed_tilt = 0.0
        self.break_mm = BREAK_MM if steady_deg else (SHAKE_BREAK_MM if shake_deg else BREAK_MM)
        self.baseline = []
        self.start = None
        self.return_from = None
        self.return_tilt = 0.0
        self.break_tilt = None
        self.reason = None
        self.lost_for_s = 0.0

    def _begin_return(self, t, tilt, reason):
        self.return_from, self.return_tilt, self.reason = t, tilt, reason

    def step(self, t, position, dt):
        """Returns (tilt_deg, finished)."""
        if t < BASELINE_S:
            if position is not None:
                self.baseline.append(position)
            return 0.0, False
        if self.start is None and self.baseline:
            middle = len(self.baseline) // 2
            self.start = (sorted(p[0] for p in self.baseline)[middle],
                          sorted(p[1] for p in self.baseline)[middle])
        tilt = min(self.max_tilt_deg, self.rate_deg_s * (t - BASELINE_S))
        ramp_end = BASELINE_S + self.max_tilt_deg / self.rate_deg_s
        if self.shake_deg and t > ramp_end:
            tilt += self.shake_deg * math.sin(2 * math.pi * SHAKE_HZ * (t - ramp_end))
        if self.freed_at is not None:
            step = STEADY_RATE_DEG_S * (t - self.freed_at)
            gap = self.steady_deg - self.freed_tilt
            tilt = self.steady_deg if step >= abs(gap) else self.freed_tilt + math.copysign(step, gap)
        self.lost_for_s = 0.0 if position is not None else self.lost_for_s + dt
        if self.return_from is None:
            if self.start is None:
                self._begin_return(t, tilt, "ball not seen at the start")
            elif self.lost_for_s > LOST_S:
                self._begin_return(t, tilt, "ball lost")
            elif position is not None and math.dist(position, self.start) > self.break_mm:
                if self.break_tilt is None:
                    self.break_tilt = tilt
                    if self.steady_deg:
                        self.freed_at, self.freed_tilt = t, tilt
                if not self.nudge_hold_s and not self.steady_deg:
                    self._begin_return(t, tilt, f"ball moved over {self.break_mm:g} mm")
            hold_s = SHAKE_S if self.shake_deg else (self.nudge_hold_s or HOLD_S)
            if self.return_from is None:
                if self.freed_at is not None:
                    if t >= self.freed_at + STEADY_S:
                        self._begin_return(t, tilt, "held the steady tilt for the full time")
                elif t >= ramp_end + hold_s:
                    self._begin_return(t, tilt, "held for the full time")
        if self.return_from is None:
            return tilt, False
        rate = SHAKE_RETURN_RATE_DEG_S if self.shake_deg else RETURN_RATE_DEG_S
        remaining = self.return_tilt - rate * (t - self.return_from)
        if remaining <= 0:
            return 0.0, True
        return remaining, False


def verdict(heading_deg, start, end):
    """Returns (moved_mm, went_deg, angle_from_heading_deg, words)."""
    dx, dy = end[0] - start[0], end[1] - start[1]
    moved = math.hypot(dx, dy)
    went = math.degrees(math.atan2(dy, dx)) % 360
    angle = abs((went - heading_deg + 180) % 360 - 180)
    if moved <= BREAK_MM:
        return moved, went, angle, "NO BREAKAWAY, direction not shown"
    if angle <= MATCH_ANGLE_DEG:
        return moved, went, angle, "rolled the expected way: fits config.yaml's directions"
    if angle >= 180 - MATCH_ANGLE_DEG:
        return moved, went, angle, "rolled the OPPOSITE way: config.yaml's directions look reversed"
    return moved, went, angle, "rolled sideways: a mix of directions, or a slope or dip"


def path_bend(rows, heading_deg, tilt_deg, start_mm=3.0, limit_mm=38.0):
    """rows are (time_s, right_mm, front_mm) while the plate holds its tilt.

    Finds the frames from where the ball starts moving until it nears the edge and fits a curve along the
    slope. A positive acceleration means it bends downhill, as config.yaml's directions predict. Returns
    (accel_along, accel_across, seconds, samples, words), or None if the ball didn't move enough to fit.
    """
    if len(rows) < 2:
        return None
    x0, y0 = rows[0][1], rows[0][2]
    moving = [i for i, row in enumerate(rows) if math.hypot(row[1] - x0, row[2] - y0) >= start_mm]
    if not moving:
        return None
    segment = []
    for row in rows[moving[0]:]:
        if math.hypot(row[1], row[2]) > limit_mm:
            break
        segment.append(row)
    if len(segment) < 10 or segment[-1][0] - segment[0][0] < 0.15:
        return None
    heading = math.radians(heading_deg)
    ux, uy = math.cos(heading), math.sin(heading)
    times = [row[0] - segment[0][0] for row in segment]
    along = [row[1] * ux + row[2] * uy for row in segment]
    across = [-row[1] * uy + row[2] * ux for row in segment]
    accel_along = 2 * _quadratic(times, along)
    accel_across = 2 * _quadratic(times, across)
    expected = 7007 * math.sin(math.radians(tilt_deg))
    if abs(accel_along) < 0.25 * expected:
        words = "path barely bent along the slope: direction not shown"
    elif accel_along > 0:
        words = "path bent DOWNHILL as predicted: fits config.yaml's directions"
    else:
        words = "path bent UPHILL against the prediction: config.yaml's directions look reversed"
    return accel_along, accel_across, segment[-1][0] - segment[0][0], len(segment), words


def _quadratic(xs, ys):
    """Least-squares x^2 coefficient, with no numpy so this module stays light."""
    n = len(xs)
    s1, s2, s3, s4 = (sum(x ** k for x in xs) for k in (1, 2, 3, 4))
    t0, t1, t2 = sum(ys), sum(x * y for x, y in zip(xs, ys)), sum(x * x * y for x, y in zip(xs, ys))
    matrix = [[n, s1, s2, t0], [s1, s2, s3, t1], [s2, s3, s4, t2]]
    for i in range(3):
        pivot = max(range(i, 3), key=lambda row: abs(matrix[row][i]))
        matrix[i], matrix[pivot] = matrix[pivot], matrix[i]
        for row in range(3):
            if row != i:
                factor = matrix[row][i] / matrix[i][i]
                matrix[row] = [a - factor * b for a, b in zip(matrix[row], matrix[i])]
    return matrix[2][3] / matrix[2][2]


def pull_pulses(servos, targets, tilt_deg):
    """Pulses a fraction of the way from the centres to the targets, where MAX_TILT_DEG is all the way."""
    fraction = tilt_deg / MAX_TILT_DEG
    return {channel: servos[channel]["neutral_us"] + fraction * (targets[channel] - servos[channel]["neutral_us"])
            for channel in targets}


def tilt_vector(heading_deg, tilt_deg):
    """Roll and pitch that slope the plate down towards the heading."""
    heading = math.radians(heading_deg)
    return -tilt_deg * math.cos(heading), -tilt_deg * math.sin(heading)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("heading", type=float, help="degrees from plate right, towards front")
    parser.add_argument("--max-tilt", type=float, default=MAX_TILT_DEG)
    parser.add_argument("--rate", type=float, default=RATE_DEG_S, help="tilt speed in deg/s, at most 2")
    parser.add_argument("--shake", type=float, default=0.0,
                        help="shake size in deg at the full tilt, at most 1.5")
    parser.add_argument("--pulses", type=float, nargs=3, metavar=("CH4", "CH5", "CH6"),
                        help="use these pulses at 3 deg instead of the geometry, each inside the saved limits")
    parser.add_argument("--steady", type=float, default=0.0,
                        help="once the shake frees the ball, hold this tilt and measure its acceleration")
    parser.add_argument("--nudge-hold", type=float, default=0.0,
                        help="hold the full tilt this many seconds, at most 15, staying tilted when the ball moves")
    parser.add_argument("--no-ball", action="store_true",
                        help="ignore the camera, for measuring the tilt with the ball off")
    parser.add_argument("--log", help="CSV path (default: stage5/ramp_HEADING_TIME.csv)")
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()
    if not 0 < args.max_tilt + args.shake <= LIMIT_TILT_DEG:
        sys.exit(f"--max-tilt plus --shake must be above 0 and at most {LIMIT_TILT_DEG:g}")
    if not 0 <= args.steady <= LIMIT_TILT_DEG:
        sys.exit(f"--steady must be from 0 to {LIMIT_TILT_DEG:g}")
    if args.steady and not args.shake:
        sys.exit("--steady needs --shake")
    if not 0 < args.rate <= 2:
        sys.exit("--rate must be above 0 and at most 2")
    if not 0 <= args.shake <= 1.5:
        sys.exit("--shake must be from 0 to 1.5")
    if not 0 <= args.nudge_hold <= 30:
        sys.exit("--nudge-hold must be from 0 to 30")
    signal.signal(signal.SIGTERM, raise_interrupt)
    signal.signal(signal.SIGHUP, raise_interrupt)

    import yaml
    from camera import Camera
    from detector import Detector
    from kinematics import tilt_to_pulses
    from servo_driver import ServoController, load_config
    from servo_trim import read_pulse_us
    from smbus2 import SMBus

    config = load_config(args.config)
    with open(args.config) as f:
        settings = yaml.safe_load(f)
    bus = SMBus(config["pca9685"]["bus"])
    controller = ServoController(config, bus)
    log_path = args.log or time.strftime(f"stage5/ramp_{args.heading:.0f}_%H%M%S.csv")
    current = {channel: read_pulse_us(controller, channel) for channel in controller.servos}
    print(f"Before: {current}", flush=True)
    for channel, pulse in current.items():
        if abs(pulse - config["servos"][channel]["neutral_us"]) > CENTRE_TOLERANCE_US:
            bus.close()
            sys.exit(f"Channel {channel} is at {pulse} us, not its centre. Nothing moved.")
    targets = dict(zip((4, 5, 6), args.pulses)) if args.pulses else None
    if targets:
        for channel, pulse in targets.items():
            controller.check(channel, pulse)
    # Refuse before moving if the far end of the ramp is outside the saved limits.
    for tilt in (args.max_tilt - args.shake, args.max_tilt + args.shake, args.steady):
        for channel, pulse in tilt_to_pulses(config, *tilt_vector(args.heading, tilt)).items():
            controller.check(channel, pulse)
    controller.position.update(current)

    detector = Detector(settings["detector"])
    ramp = Ramp(args.max_tilt, args.nudge_hold, args.rate, args.shake, args.steady)
    end = None
    held = []
    exit_code = 0
    try:
        with Camera(settings["camera"]) as camera, open(log_path, "w", newline="") as f:
            time.sleep(1)
            writer = csv.writer(f)
            writer.writerow(["time_s", "found", "right_mm", "front_mm", "tilt_deg", "pulse_4", "pulse_5", "pulse_6"])
            _, first_ns, sequence = camera.read()
            last_ns = first_ns
            finished = False
            while not finished:
                frame, timestamp_ns, sequence = camera.read(sequence)
                t = (timestamp_ns - first_ns) / 1e9
                dt = (timestamp_ns - last_ns) / 1e9
                last_ns = timestamp_ns
                found = detector.detect(frame)
                position = None if found is None else (found.plate_x_mm, found.plate_y_mm)
                tilt, finished = ramp.step(t, (0.0, 0.0) if args.no_ball else position, dt)
                pulses = (pull_pulses(controller.servos, targets, tilt) if targets
                          else tilt_to_pulses(config, *tilt_vector(args.heading, tilt)))
                for channel, pulse in pulses.items():
                    controller.set_pulse(channel, pulse)
                if position is not None:
                    # Keep the farthest point: a rolling ball carries on, and a hand can give a stray reading after.
                    if ramp.start is not None and (end is None or math.dist(position, ramp.start)
                                                   > math.dist(end, ramp.start)):
                        end = position
                    holding = (tilt == args.steady) if args.steady else (tilt >= args.max_tilt and not args.shake)
                    if ramp.return_from is None and holding:
                        held.append((t, position[0], position[1]))
                writer.writerow([f"{t:.4f}", int(position is not None),
                                 "" if position is None else f"{position[0]:.2f}",
                                 "" if position is None else f"{position[1]:.2f}", f"{tilt:.3f}",
                                 *(f"{pulses[channel]:.1f}" for channel in sorted(pulses))])
        for channel in controller.servos:
            controller.center(channel)
        print(f"Returned because: {ramp.reason}. Log: {log_path}", flush=True)
        if ramp.break_tilt is not None:
            print(f"Ball broke away by {ramp.break_tilt:.2f} deg of commanded tilt.", flush=True)
        if ramp.start is not None and end is not None and not args.no_ball:
            moved, went, angle, words = verdict(args.heading, ramp.start, end)
            print(f"Ball: right {ramp.start[0]:+.1f}, front {ramp.start[1]:+.1f} mm to right {end[0]:+.1f}, "
                  f"front {end[1]:+.1f} mm: {moved:.1f} mm, heading {went:.0f} deg, "
                  f"{angle:.0f} deg from the expected {args.heading:.0f}.", flush=True)
            print(words, flush=True)
        if (args.nudge_hold or args.steady) and not args.no_ball:
            measured_tilt = args.steady or args.max_tilt
            bend = path_bend(held, args.heading, measured_tilt, start_mm=0.0 if args.steady else 3.0)
            if bend is None:
                print("Ball didn't roll enough during the hold to judge its path.", flush=True)
            else:
                print(f"During the hold: {bend[2]:.2f} s, {bend[3]} frames, acceleration along the slope "
                      f"{bend[0]:+.0f}, across {bend[1]:+.0f} mm/s^2, free solid ball "
                      f"{7007 * math.sin(math.radians(measured_tilt)):.0f}.", flush=True)
                print(bend[4], flush=True)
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
            for channel, servo in controller.servos.items():
                controller.ramp_to(channel, servo["neutral_us"], 20)
        except Exception as exc:
            print(f"ERROR while returning: {type(exc).__name__}: {exc}. Turning outputs off", flush=True)
            controller.release()
    bus.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
