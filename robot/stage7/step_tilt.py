#!/usr/bin/env python3
"""Measure the plate's real effect on the ball: wait until the ball is still, step to a fixed tilt, hold it,
and fit the ball's acceleration. Open loop, no feedback.

    python3 stage7/step_tilt.py 30 --tilt 5 --log stage7/step_030.csv     MOVES all three servos

The heading is where the ball should roll if config.yaml's directions are right (as in tilt_ramp.py).
Nothing moves until the ball has been seen still (within --still-mm) for 1 s. The tilt rises at --rate,
holds until the ball is lost for 0.3 s, moves --max-move mm, or --hold s pass, then returns to level.
Ctrl+C or any error returns slowly to level and turns the outputs off. Nothing is saved.
"""
import argparse
import csv
import math
import signal
import sys
import time

import numpy as np
import yaml

sys.path.insert(0, ".")
from kinematics import tilt_to_pulses                     # noqa: E402
from servo_driver import ServoController, load_config     # noqa: E402
from servo_trim import read_pulse_us                      # noqa: E402

G_PER_DEG = 9810 * 5 / 7 * math.pi / 180   # free solid ball, mm/s^2 per degree of real tilt
CENTRE_TOLERANCE_US = 3
LOST_S = 0.3
STILL_S = 1.0
RETURN_RATE = 5.0


def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def tilt_vector(heading_deg, tilt_deg):
    heading = math.radians(heading_deg)
    return -tilt_deg * math.cos(heading), -tilt_deg * math.sin(heading)


def fit_accel(rows):
    t = np.array([r[0] for r in rows]); x = np.array([r[1] for r in rows]); y = np.array([r[2] for r in rows])
    t = t - t[0]
    cx, cy = np.polyfit(t, x, 2), np.polyfit(t, y, 2)
    return 2 * cx[0], 2 * cy[0], cx[1], cy[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("heading", type=float)
    parser.add_argument("--tilt", type=float, default=5.0)
    parser.add_argument("--rate", type=float, default=10.0, help="deg/s, at most 20")
    parser.add_argument("--hold", type=float, default=4.0, help="s, at most 10")
    parser.add_argument("--still-mm", type=float, default=0.6)
    parser.add_argument("--wait", type=float, default=60.0, help="longest wait for a still ball, s")
    parser.add_argument("--max-move", type=float, default=35.0)
    parser.add_argument("--log", required=True)
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    config = load_config(args.config)
    with open(args.config) as f:
        settings = yaml.safe_load(f)
    limit = settings["control"]["max_tilt_deg"]
    if not 0 < args.tilt <= limit:
        sys.exit(f"--tilt must be above 0 and at most {limit}")
    if not 0 < args.rate <= 20 or not 0 < args.hold <= 10:
        sys.exit("--rate must be 0-20 and --hold 0-10")

    from camera import Camera
    from detector import Detector
    from smbus2 import SMBus

    signal.signal(signal.SIGTERM, raise_interrupt)
    signal.signal(signal.SIGHUP, raise_interrupt)
    bus = SMBus(config["pca9685"]["bus"])
    controller = ServoController(config, bus)
    current = {ch: read_pulse_us(controller, ch) for ch in controller.servos}
    for ch, pulse in current.items():
        if abs(pulse - config["servos"][ch]["neutral_us"]) > CENTRE_TOLERANCE_US:
            bus.close()
            sys.exit(f"Channel {ch} is at {pulse} us, not its centre. Nothing moved.")
    full = tilt_to_pulses(config, *tilt_vector(args.heading, args.tilt))
    for ch, pulse in full.items():
        controller.check(ch, pulse)
    controller.position.update(current)
    print(f"Target {args.tilt:g} deg towards {args.heading:g}: pulses "
          + " / ".join(f"{full[ch]:.0f}" for ch in sorted(full)), flush=True)

    detector = Detector(settings["detector"])
    phase, tilt, phase_t = "wait", 0.0, 0.0
    recent, held, start, lost_s, reason = [], [], None, 0.0, ""
    exit_code = 0
    camera = None
    try:
        camera = Camera(settings["camera"])
        camera.start()
        time.sleep(1)
        with open(args.log, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["time_s", "phase", "found", "right_mm", "front_mm", "radius_px", "tilt_deg",
                        "pulse_4", "pulse_5", "pulse_6"])
            _, first_ns, seq = camera.read()
            last_ns = first_ns
            print("Waiting for the ball to be still...", flush=True)
            while True:
                frame, ns, seq = camera.read(seq)
                t, dt, last_ns = (ns - first_ns) / 1e9, (ns - last_ns) / 1e9, ns
                d = detector.detect(frame)
                pos = None if d is None else (d.plate_x_mm, d.plate_y_mm)
                lost_s = 0.0 if pos else lost_s + dt
                if phase == "wait":
                    recent = [r for r in recent if r[0] > t - STILL_S] + ([(t, *pos)] if pos else [])
                    if pos is None:
                        recent = []
                    elif (recent[-1][0] - recent[0][0] > STILL_S * 0.9
                          and max(r[1] for r in recent) - min(r[1] for r in recent) < args.still_mm
                          and max(r[2] for r in recent) - min(r[2] for r in recent) < args.still_mm):
                        start = (float(np.median([r[1] for r in recent])), float(np.median([r[2] for r in recent])))
                        phase, phase_t = "rise", t
                        print(f"Ball still at right {start[0]:+.1f}, front {start[1]:+.1f} mm. Tilting.", flush=True)
                    elif t > args.wait:
                        reason = "ball never still, nothing moved"
                        break
                elif phase in ("rise", "hold"):
                    if phase == "rise":
                        tilt = min(args.tilt, args.rate * (t - phase_t))
                        if tilt >= args.tilt:
                            phase, phase_t = "hold", t
                    if pos and phase == "hold":
                        held.append((t, *pos))
                    moved = pos is not None and math.dist(pos, start) > args.max_move
                    if lost_s > LOST_S or moved or (phase == "hold" and t - phase_t > args.hold):
                        reason = ("ball lost" if lost_s > LOST_S else "ball moved far" if moved
                                  else "held for the full time")
                        phase, phase_t, top = "return", t, tilt
                elif phase == "return":
                    tilt = max(0.0, top - RETURN_RATE * (t - phase_t))
                pulses = tilt_to_pulses(config, *tilt_vector(args.heading, tilt))
                if phase != "wait":
                    for ch, pulse in pulses.items():
                        controller.set_pulse(ch, pulse)
                w.writerow([f"{t:.4f}", phase, int(pos is not None),
                            "" if pos is None else f"{pos[0]:.2f}", "" if pos is None else f"{pos[1]:.2f}",
                            "" if d is None else f"{d.radius_px:.1f}", f"{tilt:.3f}",
                            *(f"{pulses[ch]:.1f}" for ch in sorted(pulses))])
                if phase == "return" and tilt == 0.0:
                    break
        for ch in controller.servos:
            controller.center(ch)
        print(f"Returned: {reason}. Log: {args.log}", flush=True)
        if len(held) >= 8:
            ax, ay, vx, vy = fit_accel(held)
            u = (math.cos(math.radians(args.heading)), math.sin(math.radians(args.heading)))
            along = ax * u[0] + ay * u[1]
            across = -ax * u[1] + ay * u[0]
            print(f"Hold: {len(held)} frames over {held[-1][0] - held[0][0]:.2f} s. Acceleration "
                  f"({ax:+.0f}, {ay:+.0f}) mm/s^2, {math.hypot(ax, ay):.0f} towards "
                  f"{math.degrees(math.atan2(ay, ax)) % 360:.0f} deg. Along the heading {along:+.0f}, across "
                  f"{across:+.0f}. Free ball at {args.tilt:g} deg: {G_PER_DEG * args.tilt:.0f}. "
                  f"k_along = {along / (G_PER_DEG * args.tilt):+.2f}", flush=True)
        else:
            print(f"Hold: only {len(held)} frames with the ball, too few to fit.", flush=True)
    except KeyboardInterrupt:
        print("\nInterrupted, returning slowly", flush=True)
        exit_code = 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}", flush=True)
        exit_code = 1
    if exit_code:
        controller.safe_shutdown(20)
    if camera is not None:
        camera.stop()
    bus.close()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
