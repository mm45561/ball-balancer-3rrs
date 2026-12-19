#!/usr/bin/env python3
"""Balance the ball at the plate centre with two PID loops. Logs every frame to a CSV file.

    python3 balance.py --simulate                         simulated ball and bus, no hardware
    python3 balance.py --seconds 20 --max-tilt 1          MOVES all three servos

The plate starts level. If the ball is lost for longer than ball_lost_s, the plate returns to level.
A timed run ends level with the signal left on. Ctrl+C, a dropped SSH session or any error returns
slowly to level, then turns the outputs off.
"""
import argparse
import csv
import signal
import sys
import time

import yaml

from kinematics import tilt_to_pulses
from pid import PID
from servo_driver import ServoController, load_config

RETURN_RATE_US_PER_S = 20
SIM_DT_S = 1 / 56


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
        controller.start()
        for channel in controller.servos:
            controller.center(channel)
            time.sleep(1)
        print(f"Level. Balancing for {args.seconds:g} s, tilt limit {args.max_tilt:g} deg. Log: {log_path}", flush=True)

        _, last_timestamp_ns, sequence = camera.read()
        started = last_print = time.monotonic()
        while time.monotonic() - started < args.seconds:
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
    parser.add_argument("--log", help="CSV path (default: run_DATE_TIME.csv)")
    parser.add_argument("--simulate", action="store_true", help="simulated ball and bus, no hardware")
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    config = load_config(args.config)
    limit = config["control"]["max_tilt_deg"]
    args.max_tilt = limit if args.max_tilt is None else args.max_tilt
    if not 0 < args.max_tilt <= limit:
        sys.exit(f"--max-tilt must be above 0 and at most {limit} (control.max_tilt_deg)")
    if not 0 < args.seconds <= 120:
        sys.exit("--seconds must be above 0 and at most 120")
    if args.simulate:
        return simulate(config, args.max_tilt)

    signal.signal(signal.SIGTERM, raise_interrupt)
    signal.signal(signal.SIGHUP, raise_interrupt)
    return run(config, args)


if __name__ == "__main__":
    sys.exit(main())
