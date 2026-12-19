#!/usr/bin/env python3
"""Ball balancer running the I-M-Robotics-Lab "Ballbot" (Rev 9) controller, ported as is.

    python3 ref_balance.py --seconds 60                 MOVES all three servos. Starts at once: put the ball on
                                                        the plate any time, no ball = plate level.
    python3 ref_balance.py --seconds 60 --scale 4       same, error multiplied 4x before their PID

Their controller (github.com/I-M-Robotics-Lab/Ball-Balancing-Robot, GPL-3.0, files runtime/PID.py and
config/pid.json) is copied below unchanged: PID on the x/y error, exponential filter on the output (alpha), then
the output vector becomes a tilt direction phi and a tilt size theta = max_theta * tanh(beta * |output|).
No estimator, no delay compensation, no stiction boost: that is all ours and stays in ball_balance_final.py.

Only the parts that differ between their robot and ours are adapted:
  * Their error is in pixels of a 200 px wide image, ours is in mm. --scale is their pixels per mm (about 1.3
    for their Pi Camera V2 under a 7 inch plate). A bigger --scale is the same as bigger gains.
  * Their camera is mounted square to the arms. Ours is turned: the ball moves about 60 deg from the commanded
    direction (measured Dec 6 with the green ball), so --rot-deg 60 turns the command back.
  * Their servo offsets level the plate. Ours keeps a slope, cancelled by --roll-bias / --pitch-bias.
  * Their max_theta is 16.3 deg (their geometry). It is kept in the tanh so the gains mean the same thing, and
    the result is then capped at --max-tilt (at most control.max_tilt_deg in config.yaml).

Sign convention (ours): positive roll accelerates the ball towards -x, positive pitch towards -y. Their phi points
along the error, so roll = theta cos(phi), pitch = theta sin(phi) pushes the ball back to the centre.

Safety: pulses clamped to the saved servo limits. A timed run ends level with the signal left on. Ctrl+C, a dropped
SSH session or any error returns slowly to level and turns the outputs off.
"""
import argparse
import csv
import math
import signal
import sys
import time
from collections import deque

# ---- their config/pid.json, unchanged
REF_GAINS = dict(kp=0.0063, ki=0.00005, kd=0.006025, alpha=0.65, beta=0.3)
REF_MAX_THETA = 16.3      # their RobotKinematics().maxtheta at h = 8.26 cm

AIR_RADIUS_PX = 46.0      # pink ball: about 56 px on the plate, smaller when lifted off it
VIEW_RADIUS_MM = 60.0     # beyond this the reading is near the ring edge and unreliable
SETTLE_MM = 5.0
RETURN_RATE_US_PER_S = 20
CENTRE_TOLERANCE_US = 3


# ---- their runtime/PID.py, unchanged
class PIDcontroller:
    def __init__(self, kp, ki, kd, alpha, beta, max_theta, conversion="linear"):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.alpha = alpha
        self.beta = beta
        self.max_theta = max_theta

        if conversion == "linear":
            self.magnitude_convert = 1
        elif conversion == "tanh":
            self.magnitude_convert = 0
        else:
            self.magnitude_convert = -1

        self.prev_out_x = 0.0
        self.prev_err_x = 0.0
        self.prev_out_y = 0.0
        self.prev_err_y = 0.0

        self.sum_err_x = 0.0
        self.sum_err_y = 0.0

        self.last_time = None

        # Anti-windup / dropout behavior
        self.I_MAX = 2000.0
        self.dropout_decay = 0.90  # 0.9 -> ramps toward 0 in ~10 cycles

    def pid(self, target, current, valid=True):
        new_time = time.perf_counter()
        dt = (new_time - self.last_time) if self.last_time is not None else (1/50)
        dt = max(0.005, min(0.05, dt))  # clamp dt for stable D/I

        if not valid:
            # Don't integrate/derivative on junk input. Ramp output toward 0.
            self.prev_out_x *= self.dropout_decay
            self.prev_out_y *= self.dropout_decay
            self.prev_err_x = 0.0
            self.prev_err_y = 0.0
            self.sum_err_x = 0.0
            self.sum_err_y = 0.0
            self.last_time = new_time

            # When theta=0, phi is irrelevant; keep 0 for determinism
            return 0.0, 0.0

        # Errors (keeping your sign convention)
        err_x = current[0] - target[0]
        err_y = current[1] - target[1]

        # Integral (once!)
        self.sum_err_x += err_x * dt
        self.sum_err_y += err_y * dt
        self.sum_err_x = max(-self.I_MAX, min(self.I_MAX, self.sum_err_x))
        self.sum_err_y = max(-self.I_MAX, min(self.I_MAX, self.sum_err_y))

        # Derivative
        d_err_x = (err_x - self.prev_err_x) / dt
        d_err_y = (err_y - self.prev_err_y) / dt

        # PID output
        pid_x = self.kp * err_x + self.ki * self.sum_err_x + self.kd * d_err_x
        pid_y = self.kp * err_y + self.ki * self.sum_err_y + self.kd * d_err_y

        # Exponential filter on output
        filtered_x = self.alpha * pid_x + (1 - self.alpha) * self.prev_out_x
        filtered_y = self.alpha * pid_y + (1 - self.alpha) * self.prev_out_y

        # Convert to spherical coordinates
        phi = math.degrees(math.atan2(filtered_y, filtered_x))
        if phi < 0:
            phi += 360.0

        r = math.sqrt(filtered_x**2 + filtered_y**2)
        if self.magnitude_convert == 1:
            theta = min(max(0.0, self.beta * r), self.max_theta)
        else:
            theta = max(0.0, self.max_theta * math.tanh(self.beta * r))

        # State update
        self.prev_err_x = err_x
        self.prev_err_y = err_y
        self.prev_out_x = filtered_x
        self.prev_out_y = filtered_y
        self.last_time = new_time

        return theta, phi


# ---- our side: their (theta, phi) to our roll/pitch, then our robot's corrections
def theta_phi_to_roll_pitch(theta, phi, max_tilt, deadzone=0.0):
    if theta > 0.05:
        theta += deadzone           # Dec 6: our plate loses about this much tilt to play in the linkage
    theta = min(theta, max_tilt)
    return theta * math.cos(math.radians(phi)), theta * math.sin(math.radians(phi))


def corrected(roll, pitch, rot_deg, roll_bias, pitch_bias):
    """Add the slope bias, then turn by rot_deg (same as ball_balance_final.py --rot-deg)."""
    r, q = roll + roll_bias, pitch + pitch_bias
    a = math.radians(rot_deg)
    return r * math.cos(a) + q * math.sin(a), -r * math.sin(a) + q * math.cos(a)


def metrics(rows):
    """rows: (t, seen, x, y, theta). Same numbers as ball_balance_final.py prints."""
    seen = [r for r in rows if r[1]]
    dist = [math.hypot(r[2], r[3]) for r in seen]
    settle = None
    for i, r in enumerate(seen):
        if all(math.hypot(q[2], q[3]) < SETTLE_MM for q in seen[i:]):
            settle = r[0]
            break
    late = [math.hypot(r[2], r[3]) for r in seen if r[0] >= 3.0]
    return dict(in_view_pct=100.0 * len(seen) / max(1, len(rows)),
                mean_dist_mm=sum(dist) / len(dist) if dist else float("nan"),
                settle_s=settle, max_after_3s_mm=max(late) if late else float("nan"),
                max_tilt_deg=max((r[4] for r in rows), default=0.0))


def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def run(args):
    import yaml
    from camera import Camera
    from detector import Detector
    from kinematics import tilt_to_pulses
    from servo_driver import ServoController, load_config
    from servo_trim import read_pulse_us
    from smbus2 import SMBus

    config = load_config(args.config)
    settings = yaml.safe_load(open(args.config))
    max_tilt = min(args.max_tilt, settings["control"]["max_tilt_deg"])
    detector = Detector(settings["detector"])
    bus = SMBus(config["pca9685"]["bus"])
    controller = ServoController(config, bus)

    # Wake the PCA9685 if needed (no separate servo_center.py step), without a jump if already centred.
    try:
        current = {ch: read_pulse_us(controller, ch) for ch in controller.servos}
    except RuntimeError:
        current = None
    if current and all(abs(p - config["servos"][ch]["neutral_us"]) <= CENTRE_TOLERANCE_US
                       for ch, p in current.items()):
        controller.position.update(current)
        print("Plate already at the centres, no jump.", flush=True)
    else:
        controller.start()
        for ch in controller.servos:
            controller.center(ch)
            time.sleep(1)
        print("Servos woken and centred.", flush=True)

    pid = PIDcontroller(args.kp, args.ki, args.kd, args.alpha, args.beta, REF_MAX_THETA, conversion="tanh")
    log_path = args.log or time.strftime("stage7/ref_%m%d_%H%M%S.csv")
    rows, clamped, exit_code, camera = [], 0, 0, None
    roll = pitch = 0.0
    last_pulses = {ch: config["servos"][ch]["neutral_us"] for ch in controller.servos}
    i2c_bad = 0

    def send(r, q):
        nonlocal clamped, last_pulses, i2c_bad
        try:
            pulses = tilt_to_pulses(config, *corrected(r, q, args.rot_deg, args.roll_bias, args.pitch_bias))
        except ValueError:
            pulses = last_pulses            # out of reach: hold the last pose
        sent = {ch: controller.clamp(ch, p) for ch, p in pulses.items()}
        ok = True
        for ch, p in sent.items():
            for _try in range(5):
                try:
                    controller.set_pulse(ch, p)
                    break
                except OSError:
                    time.sleep(0.003)
            else:
                ok = False
        if ok:
            i2c_bad = 0
        else:
            # Dec 7: an I2C glitch no longer ends the run. Skip this frame, re-wake the chip, carry on.
            i2c_bad += 1
            print(f"I2C glitch, frame skipped ({i2c_bad} in a row)", flush=True)
            try:
                controller.start()
            except OSError:
                pass
            if i2c_bad >= 25:
                raise OSError(121, "I2C failed 25 frames in a row: check the SDA/SCL/GND wires")
        clamped += sent != pulses
        last_pulses = sent
        return sent

    try:
        camera = Camera(settings["camera"])
        camera.start()
        time.sleep(1)
        print(f"Ballbot controller: kp {args.kp} ki {args.ki} kd {args.kd} alpha {args.alpha} beta {args.beta}, "
              f"scale {args.scale} px/mm, rot {args.rot_deg:g}, bias {args.roll_bias:g}/{args.pitch_bias:g}, "
              f"cap {max_tilt:g} deg, deadzone {args.deadzone:g}, kick {args.kick}. Running {args.seconds:g} s. Log: {log_path}", flush=True)
        with open(log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "found", "right_mm", "front_mm", "radius_px", "theta_deg", "phi_deg",
                        "roll_deg", "pitch_deg", "pulse_4", "pulse_5", "pulse_6"])
            seq = 0
            _, _, seq = camera.read(seq)
            t_start = time.monotonic()
            last_print = -1.0
            was_valid = False
            hist = deque()
            while time.monotonic() - t_start < args.seconds:
                frame, _, seq = camera.read(seq)
                t = time.monotonic() - t_start
                d = detector.detect(frame)
                pos = None if d is None else (d.plate_x_mm, d.plate_y_mm)
                if pos is not None and (d.radius_px < AIR_RADIUS_PX or math.hypot(*pos) > VIEW_RADIUS_MM):
                    pos = None              # lifted off the plate, or at the unreliable ring edge
                valid = pos is not None
                current = (pos[0] * args.scale, pos[1] * args.scale) if valid else (0.0, 0.0)
                if valid and not was_valid and not args.kick:
                    # Ball (re)appears: start the derivative from here, not from 0 (their code kicks 10 deg).
                    pid.prev_err_x, pid.prev_err_y = current
                was_valid = valid
                theta, phi = pid.pid((0.0, 0.0), current, valid=valid)
                # Dec 7: stiction boost. The pink ball needs about 1.5-2 deg to start rolling (log fit), so a
                # still ball away from the centre always gets at least --boost deg, pointing at the centre.
                if valid:
                    hist.append((t, pos[0], pos[1]))
                    while hist and hist[0][0] < t - 0.1:
                        hist.popleft()
                else:
                    hist.clear()
                if valid and args.boost > 0 and len(hist) > 2:
                    speed = math.hypot(hist[-1][1] - hist[0][1], hist[-1][2] - hist[0][2]) / max(hist[-1][0] - hist[0][0], 1e-3)
                    if math.hypot(*pos) > args.boost_zone and speed < 20.0 and theta < args.boost:
                        theta, phi = args.boost, math.degrees(math.atan2(pos[1], pos[0])) % 360
                roll, pitch = theta_phi_to_roll_pitch(theta, phi, max_tilt, args.deadzone)
                sent = send(roll, pitch)
                rows.append((t, valid, pos[0] if valid else None, pos[1] if valid else None, math.hypot(roll, pitch)))
                w.writerow([f"{t:.4f}", int(valid), f"{pos[0]:.2f}" if valid else "", f"{pos[1]:.2f}" if valid else "",
                            f"{d.radius_px:.1f}" if d is not None else "", f"{theta:.3f}", f"{phi:.1f}",
                            f"{roll:.3f}", f"{pitch:.3f}", *(f"{sent[ch]:.0f}" for ch in sorted(sent))])
                if t - last_print >= 1.0:
                    last_print = t
                    where = "no ball" if not valid else f"right {pos[0]:+6.1f} front {pos[1]:+6.1f} mm"
                    print(f"{t:5.1f}s {where:32s} tilt {math.hypot(roll, pitch):4.1f} deg towards {phi:5.0f}", flush=True)
        # ---- end: level slowly, signal left on
        steps = 25
        for i in range(steps, -1, -1):
            send(roll * i / steps, pitch * i / steps)
            time.sleep(0.02)
        for ch in controller.servos:
            controller.center(ch)
        m = metrics(rows)
        print(f"Finished level, signal LEFT ON. In view {m['in_view_pct']:.0f}%, mean distance "
              f"{m['mean_dist_mm']:.1f} mm, settle (within {SETTLE_MM:g} mm and stays) "
              f"{'never' if m['settle_s'] is None else f'{m['settle_s']:.2f} s'}, max distance after 3 s "
              f"{m['max_after_3s_mm']:.1f} mm, peak tilt {m['max_tilt_deg']:.1f} deg, clamped {clamped}.", flush=True)
        with open(log_path.replace(".csv", "_metrics.txt"), "w") as mf:
            mf.write(repr(dict(m, args=vars(args), clamped=clamped)) + "\n")
    except KeyboardInterrupt:
        print("\nInterrupted", flush=True)
        exit_code = 130
    except Exception as exc:
        print(f"ERROR: {type(exc).__name__}: {exc}", flush=True)
        exit_code = 1
    if exit_code:
        controller.safe_shutdown(RETURN_RATE_US_PER_S)
    if camera is not None:
        camera.stop()
    bus.close()
    return exit_code


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--seconds", type=float, default=60.0)
    p.add_argument("--kp", type=float, default=REF_GAINS["kp"])
    p.add_argument("--ki", type=float, default=REF_GAINS["ki"])
    p.add_argument("--kd", type=float, default=REF_GAINS["kd"])
    p.add_argument("--alpha", type=float, default=REF_GAINS["alpha"])
    p.add_argument("--beta", type=float, default=REF_GAINS["beta"])
    p.add_argument("--scale", type=float, default=1.3, help="their pixels per our mm (bigger = stronger)")
    p.add_argument("--max-tilt", type=float, default=10.0, help="cap, at most control.max_tilt_deg")
    p.add_argument("--rot-deg", type=float, default=60.0)
    p.add_argument("--roll-bias", type=float, default=-1.3)
    p.add_argument("--pitch-bias", type=float, default=-1.3)
    p.add_argument("--deadzone", type=float, default=0.0, help="deg added to every non-zero tilt (linkage play)")
    p.add_argument("--kick", action="store_true", help="keep their derivative kick when the ball appears")
    p.add_argument("--boost", type=float, default=0.0, help="min tilt for a still ball off-centre, deg")
    p.add_argument("--boost-zone", type=float, default=3.0, help="no boost inside this radius, mm")
    p.add_argument("--log")
    p.add_argument("--config", default="config.yaml")
    args = p.parse_args()
    if not 0 < args.seconds <= 300:
        sys.exit("--seconds must be above 0 and at most 300")
    signal.signal(signal.SIGTERM, raise_interrupt)
    signal.signal(signal.SIGHUP, raise_interrupt)
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
