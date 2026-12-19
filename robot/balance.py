#!/usr/bin/env python3
"""Balance the ball at the plate centre with two PID loops. Logs every frame to a CSV file.

    python3 balance.py --simulate                         simulated ball and bus, no hardware
    python3 balance.py --seconds 20 --max-tilt 1          MOVES all three servos
    python3 balance.py --kp 0.08 --ki 0.01 --kd 0.03      gains for this run only, config.yaml untouched
    python3 balance.py --wait-release 12                  plate stays level until the ball is let go
    python3 balance.py --center-px 362 200                plate centre for this run only
    python3 balance.py --reverse                          flip all three directions for this run only
    python3 balance.py --wait-release 60 --start-on-detect  start control when a dropped ball is first seen

The plate starts level. If it's already holding the saved centres it stays there, with no jump. Otherwise
the outputs restart and each servo jumps to its centre, so keep the ball off. If the ball is lost for longer than ball_lost_s, the plate returns to level.
A timed run ends level with the signal left on. Ctrl+C, a dropped SSH session or any error returns
slowly to level, then turns the outputs off.
"""
import argparse
import csv
import math
import signal
import sys
import time

import yaml

from kinematics import tilt_to_pulses
from pid import PID
from servo_driver import ServoController, load_config
from servo_trim import read_pulse_us

RETURN_RATE_US_PER_S = 20
SIM_DT_S = 1 / 56
CENTRE_TOLERANCE_US = 3
RELEASE_MOVED_MM = 4.0


def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


class Balancer:
    """Turns ball positions into a plate tilt. A side goes up when the ball is on that side."""

    def __init__(self, control, max_tilt_deg):
        self.max_tilt_deg = max_tilt_deg
        self.slew_deg_per_s = control["slew_deg_per_s"]
        self.ball_lost_s = control["ball_lost_s"]
        self.pid_x = self._make_pid(control)
        self.pid_y = self._make_pid(control)
        self.roll = self.pitch = 0.0
        self.lost_for_s = 0.0
        self.levelling = False

    def _make_pid(self, control):
        return PID(control["kp"], control["ki"], control["kd"], self.max_tilt_deg,
                   control["integral_limit_deg"], control["derivative_tau_s"])

    def _slew(self, current, target, dt):
        step = self.slew_deg_per_s * dt
        return current + max(-step, min(step, target - current))

    def step(self, position, dt, setpoint=(0.0, 0.0)):
        """position is (right_mm, front_mm), or None if the ball isn't seen. Returns (roll, pitch)."""
        if position is None:
            self.lost_for_s += dt
            if self.lost_for_s > self.ball_lost_s:
                if not self.levelling:
                    self.pid_x.reset()
                    self.pid_y.reset()
                self.levelling = True
                self.roll = self._slew(self.roll, 0.0, dt)
                self.pitch = self._slew(self.pitch, 0.0, dt)
            return self.roll, self.pitch

        self.lost_for_s = 0.0
        self.levelling = False
        # The PID output points towards the setpoint. The ball rolls away from a raised side,
        # so raising the side the ball is on means the opposite sign.
        roll_target = -self.pid_x.update(position[0], setpoint[0], dt)
        pitch_target = -self.pid_y.update(position[1], setpoint[1], dt)
        self.roll = self._slew(self.roll, roll_target, dt)
        self.pitch = self._slew(self.pitch, pitch_target, dt)
        return self.roll, self.pitch

    def to_level(self, dt):
        self.roll = self._slew(self.roll, 0.0, dt)
        self.pitch = self._slew(self.pitch, 0.0, dt)
        return self.roll, self.pitch


class ReleaseWatch:
    """Says when a held ball has been let go: it moved from where it was first seen, or time ran out."""

    def __init__(self, wait_s, moved_mm=RELEASE_MOVED_MM):
        self.wait_s, self.moved_mm = wait_s, moved_mm
        self.held_at = None

    def released(self, elapsed_s, position):
        if elapsed_s >= self.wait_s:
            return "timed out"
        if position is None:
            return None
        if self.held_at is None:
            self.held_at = position
        elif math.dist(position, self.held_at) >= self.moved_mm:
            return "ball moved"
        return None


class DetectWatch:
    """Says when a dropped ball is first seen. If it never is, the run ends without control."""

    def __init__(self, wait_s):
        self.wait_s = wait_s

    def released(self, elapsed_s, position):
        if position is not None:
            return "ball detected"
        if elapsed_s >= self.wait_s:
            return "no ball"
        return None


def reverse_directions(config):
    for arm in config["kinematics"]["arms"].values():
        arm["direction"] = -arm["direction"]


def centre_without_jump(controller, sleep):
    """Keep a chip already holding the centres. Otherwise restart it, which jumps. Returns True if kept."""
    try:
        current = {channel: read_pulse_us(controller, channel) for channel in controller.servos}
    except RuntimeError:
        current = None
    if current and all(abs(pulse - controller.servos[channel]["neutral_us"]) <= CENTRE_TOLERANCE_US
                       for channel, pulse in current.items()):
        controller.position.update(current)
        return True
    controller.start()
    for channel in controller.servos:
        controller.center(channel)
        sleep(1)
    return False


def send(controller, config, roll, pitch):
    """Send one tilt. Returns the pulses sent and whether any was clamped to the saved limits."""
    pulses = tilt_to_pulses(config, roll, pitch)
    sent = {channel: controller.clamp(channel, pulse_us) for channel, pulse_us in pulses.items()}
    for channel, pulse_us in sent.items():
        controller.set_pulse(channel, pulse_us)
    return sent, sent != pulses


def simulate(config, max_tilt_deg, start=(30.0, -20.0), seconds=12.0):
    from fake_bus import FakeBus
    from sim_ball import SimBall

    controller = ServoController(config, FakeBus(), sleep=lambda seconds: None)
    controller.start()
    balancer = Balancer(config["control"], max_tilt_deg)
    ball = SimBall(*start)
    for tick in range(round(seconds / SIM_DT_S)):
        roll, pitch = balancer.step(ball.measure(), SIM_DT_S)
        send(controller, config, roll, pitch)
        ball.step(roll, pitch, SIM_DT_S)
        if tick % 56 == 0:
            print(f"t={tick * SIM_DT_S:4.1f}s  right={ball.x:+6.1f} front={ball.y:+6.1f} mm   "
                  f"roll={roll:+.2f} pitch={pitch:+.2f} deg")
        if ball.fell_off():
            print("SIMULATED BALL FELL OFF")
            return 1
    print(f"End: right={ball.x:+.1f} front={ball.y:+.1f} mm")
    return 0


def run(config, args):
    from camera import Camera
    from detector import Detector
    from smbus2 import SMBus

    detector = Detector(config["detector"])
    bus = SMBus(config["pca9685"]["bus"])
    controller = ServoController(config, bus)
    balancer = Balancer(config["control"], args.max_tilt)
    log_path = args.log or time.strftime("run_%Y%m%d_%H%M%S.csv")
    frames = found = clamped = exit_code = 0
    camera = None
    log_file = open(log_path, "w", newline="")
    writer = csv.writer(log_file)
    writer.writerow(["time_s", "dt_s", "found", "right_mm", "front_mm", "radius_px", "edge",
                     "roll_deg", "pitch_deg", "pulse_4", "pulse_5", "pulse_6", "clamped"])
    try:
        camera = Camera(config["camera"])
        camera.start()
        time.sleep(1)
        kept = centre_without_jump(controller, time.sleep)
        print("Plate already at the centres, no jump." if kept else "Outputs restarted, servos centred.", flush=True)
        skip_control = False
        if args.wait_release:
            if args.start_on_detect:
                print(f"Plate level, waiting up to {args.wait_release:g} s for the ball to be first seen.",
                      flush=True)
                watch = DetectWatch(args.wait_release)
            else:
                print(f"Plate level, waiting up to {args.wait_release:g} s for the ball to be let go.",
                      flush=True)
                watch = ReleaseWatch(args.wait_release, args.release_mm)
            waited_from = time.monotonic()
            sequence = 0
            while True:
                frame, _, sequence = camera.read(sequence)
                detection = detector.detect(frame)
                position = None if detection is None else (detection.plate_x_mm, detection.plate_y_mm)
                elapsed = time.monotonic() - waited_from
                why = watch.released(elapsed, position)
                writer.writerow([f"{elapsed - args.wait_release:.4f}", "", int(position is not None),
                                 "" if position is None else f"{position[0]:.2f}",
                                 "" if position is None else f"{position[1]:.2f}",
                                 "" if detection is None else f"{detection.radius_px:.1f}",
                                 "" if detection is None else int(detection.touches_frame_edge),
                                 "0.000", "0.000", "", "", "", "0"])
                if why == "no ball":
                    print(f"No ball seen in {elapsed:.1f} s, control NOT started.", flush=True)
                    skip_control = True
                    break
                if why:
                    print(f"Control starting after {elapsed:.1f} s: {why}.", flush=True)
                    break
        if not skip_control:
            print(f"Level. Balancing for {args.seconds:g} s, tilt limit {args.max_tilt:g} deg. Log: {log_path}",
                  flush=True)

        _, last_timestamp_ns, sequence = camera.read()
        started = last_print = time.monotonic()
        while not skip_control and time.monotonic() - started < args.seconds:
            frame, timestamp_ns, sequence = camera.read(sequence)
            dt = (timestamp_ns - last_timestamp_ns) / 1e9
            last_timestamp_ns = timestamp_ns
            detection = detector.detect(frame)
            position = None if detection is None else (detection.plate_x_mm, detection.plate_y_mm)
            roll, pitch = balancer.step(position, dt)
            sent, was_clamped = send(controller, config, roll, pitch)
            frames += 1
            found += detection is not None
            clamped += was_clamped
            now = time.monotonic()
            writer.writerow([f"{now - started:.4f}", f"{dt:.4f}", int(detection is not None),
                             "" if position is None else f"{position[0]:.2f}",
                             "" if position is None else f"{position[1]:.2f}",
                             "" if detection is None else f"{detection.radius_px:.1f}",
                             "" if detection is None else int(detection.touches_frame_edge),
                             f"{roll:.3f}", f"{pitch:.3f}",
                             *(f"{sent[channel]:.0f}" for channel in sorted(sent)), int(was_clamped)])
            if now - last_print >= 0.5:
                last_print = now
                where = "ball not found" if position is None else f"right={position[0]:+6.1f} front={position[1]:+6.1f} mm"
                print(f"{now - started:5.1f}s  {where}   roll={roll:+.2f} pitch={pitch:+.2f} deg", flush=True)

        while abs(balancer.roll) > 0.001 or abs(balancer.pitch) > 0.001:
            send(controller, config, *balancer.to_level(0.02))
            time.sleep(0.02)
        for channel in controller.servos:
            controller.center(channel)
        print(f"Finished level, signal LEFT ON. Frames {frames}, ball found {found}, "
              f"clamped {clamped}.", flush=True)
    except KeyboardInterrupt:
        print("\nInterrupted", flush=True)
        exit_code = 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}", flush=True)
        exit_code = 1
    if exit_code:
        controller.safe_shutdown(RETURN_RATE_US_PER_S)
    log_file.close()
    if camera is not None:
        camera.stop()
    bus.close()
    return exit_code


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--max-tilt", type=float, help="tilt limit in degrees, at most the config value")
    parser.add_argument("--kp", type=float, help="this run only, config.yaml is not changed")
    parser.add_argument("--ki", type=float, help="this run only, config.yaml is not changed")
    parser.add_argument("--kd", type=float, help="this run only, config.yaml is not changed")
    parser.add_argument("--wait-release", type=float, default=0,
                        help="keep the plate level until the ball moves, up to this many seconds")
    parser.add_argument("--release-mm", type=float, default=RELEASE_MOVED_MM,
                        help="how far the ball must move to count as let go")
    parser.add_argument("--start-on-detect", action="store_true",
                        help="with --wait-release: start control on the first frame the ball is seen "
                             "(for a dropped ball); if it is never seen, end level without control")
    parser.add_argument("--reverse", action="store_true",
                        help="flip all three arm directions, this run only, config.yaml is not changed")
    parser.add_argument("--center-px", type=float, nargs=2, metavar=("X", "Y"),
                        help="plate centre in the image, this run only, config.yaml is not changed")
    parser.add_argument("--log", help="CSV path (default: run_DATE_TIME.csv)")
    parser.add_argument("--simulate", action="store_true", help="simulated ball and bus, no hardware")
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    config = load_config(args.config)
    limit = config["control"]["max_tilt_deg"]
    args.max_tilt = limit if args.max_tilt is None else args.max_tilt
    if not 0 < args.max_tilt <= limit:
        sys.exit(f"--max-tilt must be above 0 and at most {limit} (control.max_tilt_deg)")
    if args.start_on_detect and not args.wait_release > 0:
        sys.exit("--start-on-detect needs --wait-release SECONDS, the longest to wait for the ball")
    if not args.release_mm > 0:
        sys.exit("--release-mm must be above 0")
    if not 0 < args.seconds <= 120:
        sys.exit("--seconds must be above 0 and at most 120")
    for key in ("kp", "ki", "kd"):
        value = getattr(args, key)
        if value is not None:
            if value < 0:
                sys.exit(f"--{key} must not be negative")
            config["control"][key] = value
    if args.reverse:
        reverse_directions(config)
        print("Directions flipped for this run only.", flush=True)
    if args.center_px:
        width, height = config["camera"]["width"], config["camera"]["height"]
        if not (0 <= args.center_px[0] < width and 0 <= args.center_px[1] < height):
            sys.exit("--center-px must be inside the image")
        config["detector"]["plate_center_px"] = list(args.center_px)
    if args.simulate:
        return simulate(config, args.max_tilt)

    signal.signal(signal.SIGTERM, raise_interrupt)
    signal.signal(signal.SIGHUP, raise_interrupt)
    return run(config, args)


if __name__ == "__main__":
    sys.exit(main())
