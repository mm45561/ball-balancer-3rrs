#!/usr/bin/env python3
"""Filmed tilt test: start at an exact clock time, ramp to a tilt, hold, level slowly, log the ball throughout.

    python3 stage7/film_tilt.py 30 --tilt 10 --at 01:52:00 --log stage7/film_10deg.csv     MOVES all servos

Countdown 3, 2, 1 before --at, then ramp at --rate (2 deg/s, as tilt_ramp.py --rate 2), hold --hold s, return
at --return-rate. Same pulses as tilt_ramp.py for the same heading and tilt. Does not stop if the ball is lost.
Ctrl+C or any error returns slowly to level and turns the outputs off. Nothing is saved.
"""
import argparse
import csv
import datetime
import math
import signal
import sys
import time

import yaml

sys.path.insert(0, ".")
from kinematics import tilt_to_pulses                     # noqa: E402
from servo_driver import ServoController, load_config     # noqa: E402
from servo_trim import read_pulse_us                      # noqa: E402

LEAD_S = 3.0


def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def tilt_vector(heading_deg, tilt_deg):
    heading = math.radians(heading_deg)
    return -tilt_deg * math.cos(heading), -tilt_deg * math.sin(heading)


def summary(rows, label, t0, t1):
    s = [r for r in rows if t0 <= r[0] < t1 and r[1] is not None]
    if not s:
        return f"{label}: ball not seen"
    xs = sorted(r[1] for r in s); ys = sorted(r[2] for r in s)
    m = len(s) // 2
    return (f"{label}: right {xs[m]:+6.1f}, front {ys[m]:+6.1f} mm (median of {len(s)} frames; "
            f"right {xs[0]:+.1f}..{xs[-1]:+.1f}, front {ys[0]:+.1f}..{ys[-1]:+.1f})")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("heading", type=float)
    parser.add_argument("--tilt", type=float, default=10.0)
    parser.add_argument("--rate", type=float, default=2.0)
    parser.add_argument("--hold", type=float, default=8.0)
    parser.add_argument("--return-rate", type=float, default=1.0)
    parser.add_argument("--at", required=True, help="HH:MM:SS local time when the tilt starts")
    parser.add_argument("--log", required=True)
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    config = load_config(args.config)
    settings = yaml.safe_load(open(args.config))
    if not 0 < args.tilt <= settings["control"]["max_tilt_deg"]:
        sys.exit("--tilt above control.max_tilt_deg")
    now = datetime.datetime.now()
    hh, mm, ss = (int(v) for v in args.at.split(":"))
    start_dt = now.replace(hour=hh, minute=mm, second=ss, microsecond=0)
    lead = (start_dt - now).total_seconds()
    if not 8 <= lead <= 600:
        sys.exit(f"--at must be 8 s to 10 min ahead (it is {lead:.0f} s). Nothing moved.")

    from camera import Camera
    from detector import Detector
    from smbus2 import SMBus

    signal.signal(signal.SIGTERM, raise_interrupt)
    signal.signal(signal.SIGHUP, raise_interrupt)
    bus = SMBus(config["pca9685"]["bus"])
    controller = ServoController(config, bus)
    current = {ch: read_pulse_us(controller, ch) for ch in controller.servos}
    for ch, pulse in current.items():
        if abs(pulse - config["servos"][ch]["neutral_us"]) > 3:
            bus.close()
            sys.exit(f"Channel {ch} is at {pulse} us, not its centre. Nothing moved.")
    full = tilt_to_pulses(config, *tilt_vector(args.heading, args.tilt))
    for ch, pulse in full.items():
        controller.check(ch, pulse)
    controller.position.update(current)
    print(f"Tilt {args.tilt:g} deg towards {args.heading:g} starts at {args.at}. Full pulses "
          + " / ".join(f"{full[ch]:.0f}" for ch in sorted(full)), flush=True)

    detector = Detector(settings["detector"])
    t_start = time.time() + lead          # wall clock of tilt start
    ramp_s = args.tilt / args.rate
    hold_end = ramp_s + args.hold
    end = hold_end + args.tilt / args.return_rate
    rows, said, exit_code, camera = [], set(), 0, None
    try:
        camera = Camera(settings["camera"])
        camera.start()
        with open(args.log, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["clock", "t_s", "phase", "found", "right_mm", "front_mm", "radius_px", "tilt_deg",
                        "pulse_4", "pulse_5", "pulse_6"])
            seq = 0
            while True:
                frame, _, seq = camera.read(seq)
                t = time.time() - t_start
                if t > end + 2.0:
                    break
                for n in (3, 2, 1):
                    if t >= -n and n not in said:
                        said.add(n)
                        print(f"{n}...", flush=True)
                if t < 0:
                    tilt, phase = 0.0, "before"
                elif t < ramp_s:
                    tilt, phase = args.rate * t, "ramp"
                elif t < hold_end:
                    tilt, phase = args.tilt, "hold"
                elif t < end:
                    tilt, phase = args.tilt - args.return_rate * (t - hold_end), "level"
                else:
                    tilt, phase = 0.0, "after"
                pulses = tilt_to_pulses(config, *tilt_vector(args.heading, tilt))
                if t >= 0:
                    for ch, pulse in pulses.items():
                        controller.set_pulse(ch, pulse)
                d = detector.detect(frame)
                pos = None if d is None else (d.plate_x_mm, d.plate_y_mm)
                rows.append((t, None if pos is None else pos[0], None if pos is None else pos[1]))
                w.writerow([datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3], f"{t:.3f}", phase,
                            int(pos is not None), "" if pos is None else f"{pos[0]:.2f}",
                            "" if pos is None else f"{pos[1]:.2f}", "" if d is None else f"{d.radius_px:.1f}",
                            f"{tilt:.3f}", *(f"{pulses[ch]:.1f}" for ch in sorted(pulses))])
        for ch in controller.servos:
            controller.center(ch)
        print("Done, plate level, signal LEFT ON. Log: " + args.log, flush=True)
        print(summary(rows, "Start (3 s before tilt)", -LEAD_S, 0), flush=True)
        print(summary(rows, "Hold, first 1 s       ", ramp_s, ramp_s + 1), flush=True)
        print(summary(rows, "Hold, last 1 s        ", hold_end - 1, hold_end), flush=True)
        print(summary(rows, "After levelling       ", end, end + 2), flush=True)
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
