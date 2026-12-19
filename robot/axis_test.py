#!/usr/bin/env python3
"""Open-loop axis test: tilt towards four headings and measure where the ball really accelerates."""
import argparse, csv, math, os, sys, time
import yaml

LAG_S = 0.10
RAMP_S = 0.15
EXPECTED = 9810 * 5 / 7 * math.pi / 180


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tilt", type=float, default=2.5)
    ap.add_argument("--headings", type=float, nargs="+", default=[0, 90, 180, 270])
    ap.add_argument("--config", default="config.yaml")
    ap.add_argument("--log", default="stage8/axis_test.csv")
    args = ap.parse_args()
    if not 0 < args.tilt <= 8:
        sys.exit("--tilt must be above 0 and at most 8")
    import numpy as np
    from camera import Camera
    from detector import Detector
    from kinematics import tilt_to_pulses
    from servo_driver import ServoController, load_config
    from servo_trim import read_pulse_us
    from smbus2 import SMBus
    config = load_config(args.config)
    settings = yaml.safe_load(open(args.config))
    detector = Detector(settings["detector"])
    bus = SMBus(config["pca9685"]["bus"])
    ctl = ServoController(config, bus)
    try:
        current = {ch: read_pulse_us(ctl, ch) for ch in ctl.servos}
        at_centre = all(abs(p - config["servos"][ch]["neutral_us"]) <= 3 for ch, p in current.items())
    except RuntimeError:
        at_centre = False
    if at_centre:
        ctl.position.update(current)
    else:
        ctl.start()
        for ch in ctl.servos:
            ctl.center(ch)
            time.sleep(1)
        print("Outputs restarted, servos centred.", flush=True)

    def send(roll, pitch):
        for ch, pulse in tilt_to_pulses(config, roll, pitch).items():
            ctl.set_pulse(ch, ctl.clamp(ch, pulse))

    os.makedirs(os.path.dirname(args.log) or ".", exist_ok=True)
    camera, results, code = None, [], 0
    state = {"seq": 0}

    def read_ball():
        frame, _, state["seq"] = camera.read(state["seq"])
        d = detector.detect(frame)
        return None if d is None else (d.plate_x_mm, d.plate_y_mm)

    try:
        camera = Camera(settings["camera"])
        camera.start()
        time.sleep(1)
        with open(args.log, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["heading", "t_s", "found", "x_mm", "y_mm", "roll_deg", "pitch_deg"])
            for h in args.headings:
                print(f"\nHeading {h:g}: put the ball still at the centre, hands away. "
                      f"Tilt starts after 1 s still. Catch the ball at the edge.", flush=True)
                recent, t_wait = [], time.monotonic()
                while True:
                    pos = read_ball()
                    t = time.monotonic()
                    if t - t_wait > 120:
                        raise RuntimeError("ball not placed within 120 s")
                    if pos is None or math.hypot(*pos) > 12:
                        recent = []
                        continue
                    recent = [q for q in recent if q[0] > t - 1.0] + [(t, *pos)]
                    if (recent[-1][0] - recent[0][0] > 0.9
                            and max(q[1] for q in recent) - min(q[1] for q in recent) < 1.0
                            and max(q[2] for q in recent) - min(q[2] for q in recent) < 1.0):
                        break
                ux, uy = math.cos(math.radians(h)), math.sin(math.radians(h))
                rows, lost_since, roll, pitch = [], None, 0.0, 0.0
                t_start = time.monotonic()
                while True:
                    pos = read_ball()
                    t = time.monotonic() - t_start
                    k = min(1.0, t / RAMP_S)
                    roll, pitch = -args.tilt * k * ux, -args.tilt * k * uy
                    send(roll, pitch)
                    rows.append((t, pos))
                    w.writerow([f"{h:g}", f"{t:.4f}", int(pos is not None),
                                "" if pos is None else f"{pos[0]:.2f}", "" if pos is None else f"{pos[1]:.2f}",
                                f"{roll:.3f}", f"{pitch:.3f}"])
                    if pos is None:
                        if lost_since is None:
                            lost_since = t
                        if t - lost_since > 0.2:
                            break
                    else:
                        lost_since = None
                        if math.hypot(*pos) > 40:
                            break
                    if t > 1.5:
                        break
                for i in range(1, 11):
                    send(roll * (1 - i / 10), pitch * (1 - i / 10))
                    time.sleep(0.03)
                send(0.0, 0.0)
                pts = [(t, p[0], p[1]) for t, p in rows if p is not None and t >= RAMP_S + LAG_S]
                if len(pts) < 6:
                    pts = [(t, p[0], p[1]) for t, p in rows if p is not None and t >= LAG_S]
                if len(pts) < 6:
                    print(f"Heading {h:g}: too few frames ({len(pts)}), not counted.", flush=True)
                    continue
                tt = np.array([q[0] for q in pts])
                tt = tt - tt.mean()
                cx = np.polyfit(tt, [q[1] for q in pts], 2)
                cy = np.polyfit(tt, [q[2] for q in pts], 2)
                ax, ay = 2 * cx[0], 2 * cy[0]
                acc = math.hypot(ax, ay)
                meas = math.degrees(math.atan2(ay, ax)) % 360
                moved = math.degrees(math.atan2(pts[-1][2] - pts[0][2], pts[-1][1] - pts[0][1])) % 360
                err = wrap(meas - h)
                results.append((h, ax, ay, err, acc / args.tilt))
                print(f"Heading {h:5.0f}: accel towards {meas:5.0f} (moved {moved:5.0f}), error {err:+5.0f} deg, "
                      f"{acc:5.0f} mm/s2 = {acc / args.tilt:4.0f} per deg (expected ~{EXPECTED * 0.94:.0f}), "
                      f"{len(pts)} frames", flush=True)
        if results:
            errs = [math.radians(r[3]) for r in results]
            mean_err = math.degrees(math.atan2(sum(math.sin(e) for e in errs), sum(math.cos(e) for e in errs)))
            gain = sum(r[4] for r in results) / len(results)
            print(f"\nSUMMARY: mean direction error {mean_err:+.0f} deg, mean gain {gain:.0f} per deg "
                  f"(expected ~{EXPECTED * 0.94:.0f}), {len(results)} headings.", flush=True)
            if len(results) == 4 and sorted(r[0] % 360 for r in results) == [0, 90, 180, 270]:
                sx = sum(r[1] for r in results) / 4
                sy = sum(r[2] for r in results) / 4
                print(f"Constant push: {math.hypot(sx, sy):.0f} mm/s2 towards "
                      f"{math.degrees(math.atan2(sy, sx)) % 360:.0f} deg, about "
                      f"{math.hypot(sx, sy) / EXPECTED:.2f} deg of slope.", flush=True)
        for ch in ctl.servos:
            ctl.center(ch)
        print("Finished level, signal LEFT ON.", flush=True)
    except KeyboardInterrupt:
        print("\nInterrupted", flush=True)
        code = 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}", flush=True)
        code = 1
    if code:
        ctl.safe_shutdown(20)
    if camera is not None:
        camera.stop()
    bus.close()
    return code


if __name__ == "__main__":
    sys.exit(main())
