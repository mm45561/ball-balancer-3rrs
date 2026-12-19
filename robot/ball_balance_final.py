#!/usr/bin/env python3
"""Final ball balancer: model-based estimator with delay compensation, PID on the predicted state, stiction
handling, out-of-view recovery, three start modes, metrics and a CSV log.

    python3 ball_balance_final.py --simulate --mode drop             simulated ball and plate, no hardware
    python3 ball_balance_final.py --mode hold --seconds 60            MOVES all three servos (starts when the
                                                                      placed ball has been still for 1 s)
    python3 ball_balance_final.py --mode release --seconds 20         starts when a held ball is let go
    python3 ball_balance_final.py --mode drop --seconds 20            starts when a dropped ball lands

Plant, measured Nov 5 2026 (stage7/film_10deg_30.csv, filmed): real tilt = 0.94 x commanded, total delay from
command to camera reading about 0.10 s (camera about 0.025 s + servo and plate about 0.075 s), the ball breaks
free at about 0.3 deg, rolling friction negligible. Directions -1 in config.yaml (filmed).

Sign convention (as balance.py and sim_ball.py): positive roll accelerates the ball towards -x (left), positive
pitch towards -y (back). So the plate tilt pushing a ball at +x back to the centre is a positive roll.

Safety: tilt capped at control.max_tilt_deg with a soft (tanh) limit, slewed at control.slew_deg_per_s, pulses
clamped to the saved servo limits. If the ball is out of view, the plate keeps pushing it back towards the
centre from its last known position and speed for up to RECOVER_S, then levels. A timed run ends level with
the signal left on. Ctrl+C, a dropped SSH session or any error returns slowly to level and turns outputs off.
Gains are only read here; nothing is written to config.yaml.
"""
import argparse
import csv
import math
import random
import signal
import sys
import time
from collections import deque

G_ROLL = 9810.0 * 5 / 7  # solid ball (pink)

# Measured plant (see docstring)
PLATE_GAIN = 0.94
CAMERA_LATENCY_S = 0.025
SERVO_LAG_S = 0.075
BREAKAWAY_DEG = 0.3

# Defaults, tuned in simulation against the measured plant (python3 ball_balance_final.py --simulate --sweep)
DEFAULTS = dict(kp=0.12, kd=0.055, ki=0.12)   # deg per mm, deg per mm/s, deg per mm*s (simulation, Nov 5)

KI_ZONE_MM = 30.0          # integral only near the centre ...
KI_SLOW_MM_S = 25.0        # ... and while the ball is slow
INTEGRAL_LIMIT_DEG = 3.0
STICTION_MIN_DEG = 0.45    # a slow ball off-centre always gets at least this much tilt
STICTION_SLOW_MM_S = 1000.0
STICTION_SLOW_B_MM_S = 40.0       # variants B and C
STICTION_VARIANT = "A"            # A original, B speed-limited floor, C speed-limited and braking-aware
EST_STUCK_FIX = False
STUCK_WINDOW_S = 0.30
STUCK_RANGE_MM = 1.0
SLOPE_TRIM = False
TRIM_RATE = 0.015
TRIM_ZONE_MM = 45.0
TRIM_SLOW_MM_S = 60.0
TRIM_LIMIT_DEG = 4.0
HARD_TILT_CAP = False
_V4 = dict(frames=0, stuck=0, ctl=None)
UNSTICK_RESET = False
VECTOR_SLEW = False
INPUT_GUARD = False
DIAG = None
ABC_FEATURES = ('unstick_reset', 'vector_slew', 'input_guard')                 # filled in by install_abc.py with the fixes actually installed
STICTION_ZONE_MM = 3.0     # no boost inside this (the deadband)
UNSTICK_DRIFT_MM = 2.0     # still = the average position barely changes over the window (jitter is allowed)
UNSTICK_WILD_MM = 12.0     # but not if it is thrashing around more than this
UNSTICK_WINDOW_S = 0.8     # a ball that stays within UNSTICK_STILL_MM for this long ...
UNSTICK_STILL_MM = 5.0
UNSTICK_MIN_DIST_MM = 4.0  # ... and rests farther than this from the centre gets an extra push
UNSTICK_RATE_DEG_S = 2.5   # the push grows by this much per second until the ball moves
RECOVER_S = 0.5            # out of view: keep pushing back this long, then level
VIEW_RADIUS_MM = 60.0      # beyond this the reading is near the ring edge and unreliable
GATE_MM = 25.0             # a reading this far from the prediction restarts the estimator
AIR_RADIUS_PX = 46.0  # pink ball (~56 px on plate)
SETTLE_MM = 5.0
RETURN_RATE_US_PER_S = 20
CENTRE_TOLERANCE_US = 3


# ----------------------------------------------------------------------------------------------- estimator
class AxisEstimator:
    """Alpha-beta filter for one axis, driven by the known plate acceleration so it can coast through
    dropouts and predict ahead. Position in mm, speed in mm/s."""

    def __init__(self, alpha=0.45, beta=0.12, warm_frames=3):
        self.alpha, self.beta, self.warm_frames = alpha, beta, warm_frames
        self.x = self.v = 0.0
        self.ready = False
        self.warm = 0
        self.last_z = None

    def reset(self, z):
        self.x, self.v, self.ready, self.warm, self.last_z = z, 0.0, True, 0, z

    def propagate(self, accel, dt):
        self.x += self.v * dt + 0.5 * accel * dt * dt
        self.v += accel * dt

    def correct(self, z, dt):
        r = z - self.x
        if self.warm < self.warm_frames:
            # First frames after a (re)start: trust the camera, take the speed from successive readings.
            if self.last_z is not None and dt > 0 and self.warm > 0:
                self.v = 0.5 * self.v + 0.5 * (z - self.last_z) / dt
            self.x = z
            self.warm += 1
        else:
            self.x += self.alpha * r
            self.v += self.beta * r / max(dt, 1e-3)
        self.last_z = z
        return r


class Estimator:
    """Ball state in plate mm, with the commanded tilt history to account for the servo lag."""

    def __init__(self, plate_gain=PLATE_GAIN, servo_lag_s=SERVO_LAG_S, camera_latency_s=CAMERA_LATENCY_S):
        self.ex, self.ey = AxisEstimator(), AxisEstimator()
        self.c = G_ROLL * plate_gain
        self.servo_lag_s = servo_lag_s
        self.camera_latency_s = camera_latency_s
        self.commands = deque()      # (time_sent, roll, pitch)
        self.t = None                # time the state refers to
        self.recent = deque()        # (t, x, y) recent readings, for the stuck test
        self.stuck = False

    def ready(self):
        return self.ex.ready

    def record_command(self, t, roll, pitch):
        self.commands.append((t, roll, pitch))
        while len(self.commands) > 2 and self.commands[1][0] < t - 1.0:
            self.commands.popleft()

    def _tilt_at(self, t):
        """Real plate tilt at time t: the command sent servo_lag earlier."""
        roll = pitch = 0.0
        for ts, r, p in self.commands:
            if ts <= t - self.servo_lag_s:
                roll, pitch = r, p
            else:
                break
        return roll, pitch

    def _accel(self, t):
        if EST_STUCK_FIX and self.stuck:
            return 0.0, 0.0
        roll, pitch = self._tilt_at(t)
        return -self.c * math.sin(math.radians(roll)), -self.c * math.sin(math.radians(pitch))

    def _advance(self, ex, ey, t0, t1, step=0.005):
        t = t0
        while t < t1 - 1e-9:
            h = min(step, t1 - t)
            ax, ay = self._accel(t)
            ex.propagate(ax, h)
            ey.propagate(ay, h)
            t += h

    def update(self, t_read, z):
        """z is (x, y) in mm read at t_read, or None. Returns the residual (mm) or None."""
        t_meas = t_read - self.camera_latency_s
        if EST_STUCK_FIX:
            if z is None:
                self.recent.clear(); self.stuck = False
            else:
                self.recent.append((t_meas, z[0], z[1]))
                while self.recent and self.recent[0][0] < t_meas - STUCK_WINDOW_S:
                    self.recent.popleft()
                xs = [r[1] for r in self.recent]; ys = [r[2] for r in self.recent]
                self.stuck = (len(self.recent) >= 8 and self.recent[-1][0] - self.recent[0][0] >= 0.8 * STUCK_WINDOW_S
                              and max(xs) - min(xs) < STUCK_RANGE_MM and max(ys) - min(ys) < STUCK_RANGE_MM)
                _V4["frames"] += 1
                _V4["stuck"] += self.stuck
        if z is None:
            if self.ready() and self.t is not None:
                self._advance(self.ex, self.ey, self.t, t_meas)
                self.t = t_meas
            return None
        if not self.ready():
            self.ex.reset(z[0]); self.ey.reset(z[1]); self.t = t_meas
            return 0.0
        dt = max(t_meas - self.t, 1e-3)
        self._advance(self.ex, self.ey, self.t, t_meas)
        self.t = t_meas
        if math.hypot(z[0] - self.ex.x, z[1] - self.ey.x) > GATE_MM:
            vx, vy = self.ex.v, self.ey.v
            self.ex.reset(z[0]); self.ey.reset(z[1])
            self.ex.v, self.ey.v = vx, vy
            return None
        rx = self.ex.correct(z[0], dt)
        ry = self.ey.correct(z[1], dt)
        if EST_STUCK_FIX and self.stuck:
            self.ex.v *= 0.5
            self.ey.v *= 0.5
        return math.hypot(rx, ry)

    def predict(self, t_now, ahead_s):
        """State (x, y, vx, vy) at t_now + ahead_s, assuming commands already sent stay as they are."""
        ex, ey = AxisEstimator(), AxisEstimator()
        ex.x, ex.v, ey.x, ey.v = self.ex.x, self.ex.v, self.ey.x, self.ey.v
        self._advance(ex, ey, self.t, t_now + ahead_s)
        return ex.x, ey.x, ex.v, ey.v

    def restart(self):
        self.ex, self.ey = AxisEstimator(), AxisEstimator()
        self.t = None
        self.recent.clear(); self.stuck = False


# ------------------------------------------------------------------------------------------- controller
class Controller:
    """PID on the predicted state for each axis, gains in plate degrees. Output (roll, pitch) in degrees."""

    def __init__(self, kp, kd, ki, max_tilt_deg, slew_deg_per_s, setpoint=(0.0, 0.0)):
        self.kp, self.kd, self.ki = kp, kd, ki
        self.max_tilt = max_tilt_deg
        self.slew = slew_deg_per_s
        self.setpoint = setpoint
        self.ix = self.iy = 0.0
        self.roll = self.pitch = 0.0
        self.trim_x = self.trim_y = 0.0
        _V4["ctl"] = self

    def reset_integral(self):
        self.ix = self.iy = 0.0

    def _axis(self, e, v, integral, dt):
        if abs(e) < KI_ZONE_MM and abs(v) < KI_SLOW_MM_S:
            integral = max(-INTEGRAL_LIMIT_DEG, min(INTEGRAL_LIMIT_DEG, integral + self.ki * e * dt))
        return self.kp * e + self.kd * v + integral, integral

    def target(self, x, y, vx, vy, dt):
        ex, ey = x - self.setpoint[0], y - self.setpoint[1]
        roll, ix = self._axis(ex, vx, self.ix, dt)
        pitch, iy = self._axis(ey, vy, self.iy, dt)
        # Stiction: a slow ball off-centre gets at least STICTION_MIN_DEG towards the centre.
        dist, speed = math.hypot(ex, ey), math.hypot(vx, vy)
        mag = math.hypot(roll, pitch)
        slow_limit = STICTION_SLOW_MM_S if STICTION_VARIANT == "A" else STICTION_SLOW_B_MM_S
        braking = (ex * roll + ey * pitch) < 0.0
        floor_ok = dist > STICTION_ZONE_MM and speed < slow_limit and mag < STICTION_MIN_DEG
        blocked = floor_ok and STICTION_VARIANT == "C" and braking
        if blocked:
            floor_ok = False
        self.flags = dict(raw=(roll, pitch), braking=braking, floor=floor_ok, blocked=blocked)
        if floor_ok:
            roll, pitch = STICTION_MIN_DEG * ex / dist, STICTION_MIN_DEG * ey / dist
            mag = STICTION_MIN_DEG
        if SLOPE_TRIM:
            if getattr(self, 'trim_learn', True) and dist < TRIM_ZONE_MM and speed < TRIM_SLOW_MM_S:
                self.trim_x += TRIM_RATE * ex * dt
                self.trim_y += TRIM_RATE * ey * dt
                tm = math.hypot(self.trim_x, self.trim_y)
                if tm > TRIM_LIMIT_DEG:
                    self.trim_x *= TRIM_LIMIT_DEG / tm
                    self.trim_y *= TRIM_LIMIT_DEG / tm
            roll += self.trim_x
            pitch += self.trim_y
            mag = math.hypot(roll, pitch)
        # Soft limit to the tilt cap, keeping the direction.
        if mag > 1e-9:
            soft = self.max_tilt * math.tanh(mag / self.max_tilt)
            roll, pitch = roll * soft / mag, pitch * soft / mag
            # Anti-windup: keep the integral only if the output is not pressed against the cap.
            if mag < 0.9 * self.max_tilt:
                self.ix, self.iy = ix, iy
        return roll, pitch

    def step_towards(self, roll_t, pitch_t, dt):
        s = self.slew * dt
        if VECTOR_SLEW:
            dr, dp = roll_t - self.roll, pitch_t - self.pitch
            step = math.hypot(dr, dp)
            if step <= s:
                self.roll, self.pitch = roll_t, pitch_t
            else:
                self.roll += dr * s / step
                self.pitch += dp * s / step
            return self.roll, self.pitch
        self.roll += max(-s, min(s, roll_t - self.roll))
        self.pitch += max(-s, min(s, pitch_t - self.pitch))
        return self.roll, self.pitch


# --------------------------------------------------------------------------------------------- balancer
class Balancer:
    """Ties the estimator and controller together and handles view losses. step() returns (roll, pitch)."""

    def __init__(self, gains, max_tilt_deg, slew_deg_per_s, plate_gain=PLATE_GAIN):
        self.est = Estimator(plate_gain=plate_gain)
        self.ctl = Controller(gains["kp"], gains["kd"], gains["ki"], max_tilt_deg, slew_deg_per_s)
        self.lost_since = None
        self.state = "track"
        self.hist = deque()
        self.push = 0.0

    def unstick(self, t, z, roll_t, pitch_t, dt):
        """A ball resting away from the centre because the tilt is too weak to move it: grow an extra tilt
        towards the centre until it moves. Reset as soon as the ball moves or is near the centre."""
        if z is None:
            return roll_t, pitch_t
        self.hist.append((t, z[0], z[1]))
        while self.hist and t - self.hist[0][0] > UNSTICK_WINDOW_S:
            self.hist.popleft()
        xs = [h[1] for h in self.hist]
        ys = [h[2] for h in self.hist]
        dist = math.hypot(z[0], z[1])
        n = len(xs)
        half = n // 2
        still = (n >= 8 and t - self.hist[0][0] > 0.8 * UNSTICK_WINDOW_S
                 and abs(sum(xs[half:]) / (n - half) - sum(xs[:half]) / half) < UNSTICK_DRIFT_MM
                 and abs(sum(ys[half:]) / (n - half) - sum(ys[:half]) / half) < UNSTICK_DRIFT_MM
                 and max(xs) - min(xs) < UNSTICK_WILD_MM and max(ys) - min(ys) < UNSTICK_WILD_MM)
        if still and dist > UNSTICK_MIN_DIST_MM:
            self.push = min(self.push + UNSTICK_RATE_DEG_S * dt, self.ctl.max_tilt)
        else:
            self.push = max(0.0, self.push - 3 * UNSTICK_RATE_DEG_S * dt)
        if self.push > 0.0 and dist > 1e-9:
            roll_t += self.push * z[0] / dist
            pitch_t += self.push * z[1] / dist
            mag = math.hypot(roll_t, pitch_t)
            if mag > self.ctl.max_tilt:
                roll_t, pitch_t = roll_t * self.ctl.max_tilt / mag, pitch_t * self.ctl.max_tilt / mag
        return roll_t, pitch_t

    def step(self, t, z, dt):
        if INPUT_GUARD:
            dt, z = _abc_guard_inputs(self, t, z, dt)
        if z is not None and math.hypot(*z) > VIEW_RADIUS_MM:
            z = None
        self.est.update(t, z)
        if z is not None:
            self.lost_since = None
        elif self.lost_since is None:
            self.lost_since = t
        lost_for = 0.0 if self.lost_since is None else t - self.lost_since
        if not self.est.ready() or lost_for > RECOVER_S:
            if self.est.ready():
                self.est.restart()
                self.ctl.reset_integral()
            self.state = "level"
            if UNSTICK_RESET and hasattr(self, "push"):
                self.push = 0.0
                self.hist.clear()
            roll, pitch = self.ctl.step_towards(0.0, 0.0, dt)
        else:
            self.state = "recover" if lost_for > 0 else "track"
            self.ctl.trim_learn = z is not None   # learn only from a fresh reading, freeze at the first miss
            x, y, vx, vy = self.est.predict(t, SERVO_LAG_S)
            roll_t, pitch_t = self.ctl.target(x, y, vx, vy, dt)
            roll_t, pitch_t = self.unstick(t, z, roll_t, pitch_t, dt)
            roll, pitch = self.ctl.step_towards(roll_t, pitch_t, dt)
            if HARD_TILT_CAP:
                m_ = math.hypot(roll, pitch)
                if m_ > self.ctl.max_tilt:
                    roll, pitch = roll * self.ctl.max_tilt / m_, pitch * self.ctl.max_tilt / m_
                    self.ctl.roll, self.ctl.pitch = roll, pitch
        if SLOPE_TRIM:
            self.est.record_command(t, roll - self.ctl.trim_x, pitch - self.ctl.trim_y)
        else:
            self.est.record_command(t, roll, pitch)
        return roll, pitch


# -------------------------------------------------------------------------------------------- simulation
class SimPlant:
    """Ball on the measured plate: plate gain, servo lag, camera latency and noise, stiction, view edge,
    random dropouts. Positions in mm."""

    def __init__(self, x, y, vx=0.0, vy=0.0, seed=1, plate_gain=PLATE_GAIN, servo_lag_s=SERVO_LAG_S,
                 camera_latency_s=CAMERA_LATENCY_S, noise_mm=0.3, dropout=0.03, breakaway_deg=BREAKAWAY_DEG,
                 slope_deg=(0.1, 0.0), plate_radius_mm=71.0):
        self.x, self.y, self.vx, self.vy = x, y, vx, vy
        self.rng = random.Random(seed)
        self.plate_gain, self.servo_lag_s, self.cam = plate_gain, servo_lag_s, camera_latency_s
        self.noise, self.dropout, self.breakaway = noise_mm, dropout, breakaway_deg
        self.slope = slope_deg
        self.plate_radius = plate_radius_mm
        self.cmds = deque([(-1.0, 0.0, 0.0)])
        self.hist = deque([(-1.0, x, y)])
        self.t = 0.0
        self.off = False

    def command(self, roll, pitch):
        self.cmds.append((self.t, roll, pitch))

    def _tilt(self):
        r = p = 0.0
        for ts, rr, pp in self.cmds:
            if ts <= self.t - self.servo_lag_s:
                r, p = rr, pp
        while len(self.cmds) > 2 and self.cmds[1][0] <= self.t - self.servo_lag_s:
            self.cmds.popleft()
        return r * self.plate_gain + self.slope[0], p * self.plate_gain + self.slope[1]

    def advance(self, dt, sub=0.002):
        n = max(1, int(round(dt / sub)))
        for _ in range(n):
            h = dt / n
            r, p = self._tilt()
            if (math.hypot(self.vx, self.vy) < 1.0 and math.hypot(r, p) < self.breakaway):
                self.vx = self.vy = 0.0
            else:
                self.vx -= G_ROLL * math.sin(math.radians(r)) * h
                self.vy -= G_ROLL * math.sin(math.radians(p)) * h
                self.x += self.vx * h
                self.y += self.vy * h
            self.t += h
            self.hist.append((self.t, self.x, self.y))
            if math.hypot(self.x, self.y) > self.plate_radius:
                self.off = True
        while len(self.hist) > 2 and self.hist[1][0] <= self.t - self.cam:
            self.hist.popleft()

    def measure(self):
        _, x, y = self.hist[0]
        if self.off or math.hypot(x, y) > VIEW_RADIUS_MM + 5 or self.rng.random() < self.dropout:
            return None
        return x + self.rng.gauss(0, self.noise), y + self.rng.gauss(0, self.noise)


def simulate(gains, max_tilt, slew, x0, y0, vx0=0.0, vy0=0.0, seconds=10.0, seed=1, plant_kw=None, log=None):
    plant = SimPlant(x0, y0, vx0, vy0, seed=seed, **(plant_kw or {}))
    bal = Balancer(gains, max_tilt, slew)
    dt = 1 / 56
    rows = []
    t = 0.0
    while t < seconds:
        z = plant.measure()
        roll, pitch = bal.step(t, z, dt)
        plant.command(roll, pitch)
        rows.append((t, z is not None, plant.x, plant.y, roll, pitch, bal.state))
        plant.advance(dt)
        t += dt
        if plant.off:
            break
    return metrics(rows, true_pos=True), plant.off, rows


def metrics(rows, true_pos=False):
    """rows: (t, seen, x, y, roll, pitch, state). Returns a dict of run metrics."""
    if not rows:
        return {}
    seen = [r for r in rows if r[1]]
    pos = [r for r in rows if (true_pos or r[1]) and r[2] is not None]
    dist = [math.hypot(r[2], r[3]) for r in pos]
    settle = None
    for i, r in enumerate(pos):
        if all(math.hypot(q[2], q[3]) < SETTLE_MM for q in pos[i:]):
            settle = r[0] - rows[0][0]
            break
    tail = [math.hypot(r[2], r[3]) for r in pos if settle is not None and r[0] - rows[0][0] >= settle]
    late = [math.hypot(r[2], r[3]) for r in pos if r[0] - rows[0][0] >= 3.0]
    return dict(frames=len(rows), in_view_pct=100.0 * len(seen) / len(rows),
                mean_dist_mm=sum(dist) / len(dist) if dist else float("nan"),
                max_after_settle_mm=max(tail) if tail else float("nan"),
                settle_s=settle, max_after_3s_mm=max(late) if late else float("nan"),
                max_tilt_deg=max(math.hypot(r[4], r[5]) for r in rows))


def sim_suite(gains, max_tilt, slew, seeds=(1, 2, 3, 4, 5), verbose=True):
    """The hardware steps in simulation. Returns the worst-case numbers."""
    # Landing speeds from the Nov 5 drop logs: about 30-100 mm/s sideways once on the plate.
    cases = [("placed 10 mm", 10, 0, 0, 0), ("released 25 mm", -15, 20, 0, 0), ("nudge 150 mm/s", 0, 0, 150, 60),
             ("drop 2 cm", 15, -10, 50, -35), ("drop 5 cm", -20, 12, 85, -50), ("drop 10 cm", 22, 18, -120, 90),
             ("hard 250 mm/s", 20, 15, -200, -150)]
    worst = {}
    for name, x, y, vx, vy in cases:
        res = []
        for seed in seeds:
            m, off, _ = simulate(gains, max_tilt, slew, x, y, vx, vy, seconds=8.0, seed=seed)
            res.append((m, off))
        fell = sum(o for _, o in res)
        settle = [m["settle_s"] for m, o in res if not o and m["settle_s"] is not None]
        worst[name] = dict(fell=fell, settle_max=max(settle) if len(settle) == len(seeds) else None,
                           max_after=max((m["max_after_3s_mm"] for m, o in res if not o), default=None),
                           tilt=max(m["max_tilt_deg"] for m, _ in res))
        if verbose:
            w = worst[name]
            print(f"  {name:15s} fell {fell}/{len(seeds)}  settle(worst) "
                  f"{'-' if w['settle_max'] is None else f'{w['settle_max']:.2f} s'}  "
                  f"max after 3 s {'-' if w['max_after'] is None else f'{w['max_after']:.1f} mm'}  "
                  f"peak tilt {w['tilt']:.1f} deg")
    return worst


# ------------------------------------------------------------------------------------------------ hardware
def raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def run_hardware(args, gains):
    import yaml
    from camera import Camera
    from detector import Detector
    from kinematics import tilt_to_pulses as _t2p

    def tilt_to_pulses(cfg, r, q):
        # Dec 6: the measured plate response is rotated, and the plate has a fixed slope.
        r, q = r + args.roll_bias, q + args.pitch_bias
        a = math.radians(args.rot_deg)
        return _t2p(cfg, r * math.cos(a) + q * math.sin(a), -r * math.sin(a) + q * math.cos(a))
    from servo_driver import ServoController, load_config
    from servo_trim import read_pulse_us
    from smbus2 import SMBus

    config = load_config(args.config)
    settings = yaml.safe_load(open(args.config))
    control = settings["control"]
    max_tilt = min(args.max_tilt or control["max_tilt_deg"], control["max_tilt_deg"])
    detector = Detector(settings["detector"])
    bus = SMBus(config["pca9685"]["bus"])
    controller = ServoController(config, bus)
    current = {ch: read_pulse_us(controller, ch) for ch in controller.servos}
    if all(abs(p - config["servos"][ch]["neutral_us"]) <= CENTRE_TOLERANCE_US for ch, p in current.items()):
        controller.position.update(current)
        print("Plate already at the centres, no jump.", flush=True)
    else:
        controller.start()
        for ch in controller.servos:
            controller.center(ch)
            time.sleep(1)
        print("Outputs restarted, servos centred.", flush=True)

    bal = Balancer(gains, max_tilt, control["slew_deg_per_s"])
    log_path = args.log or time.strftime("stage7/final_%Y%m%d_%H%M%S.csv")
    rows, exit_code, camera = [], 0, None
    clamped = 0
    try:
        camera = Camera(settings["camera"])
        camera.start()
        time.sleep(1)
        with open(log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "phase", "state", "found", "right_mm", "front_mm", "radius_px", "est_x", "est_y",
                        "est_vx", "est_vy", "roll_deg", "pitch_deg", "pulse_4", "pulse_5", "pulse_6", "clamped"])
            seq = 0
            # ---- wait for the start condition
            print(f"Mode {args.mode}: gains kp {gains['kp']} kd {gains['kd']} ki {gains['ki']}, tilt cap "
                  f"{max_tilt:g} deg. Waiting up to {args.wait:g} s.", flush=True)
            t0 = time.monotonic()
            held_at, started, recent = None, ("free mode: throw the ball anywhere" if args.mode == "free" else None), []
            while started is None:
                frame, _, seq = camera.read(seq)
                t = time.monotonic() - t0
                d = detector.detect(frame)
                pos = None if d is None else (d.plate_x_mm, d.plate_y_mm)
                w.writerow([f"{t - args.wait:.4f}", "wait", "", int(pos is not None),
                            "" if pos is None else f"{pos[0]:.2f}", "" if pos is None else f"{pos[1]:.2f}",
                            "" if d is None else f"{d.radius_px:.1f}"] + [""] * 9 + ["0"])
                if args.mode == "hold":
                    # Start once the ball has been still for 1 s, so the hand placing it is clear.
                    recent = [p for p in recent if p[0] > t - 1.0] + ([(t, *pos)] if pos else [])
                    if pos is None:
                        recent = []
                    elif (recent[-1][0] - recent[0][0] > 0.9
                          and max(p[1] for p in recent) - min(p[1] for p in recent) < 1.0
                          and max(p[2] for p in recent) - min(p[2] for p in recent) < 1.0):
                        started = "ball still for 1 s"
                if pos is not None:
                    if args.mode == "hold":
                        pass
                    elif args.mode == "drop" and d.radius_px >= AIR_RADIUS_PX:
                        started = "ball landed"
                    elif args.mode == "release":
                        if held_at is None:
                            held_at = pos
                        elif math.dist(pos, held_at) >= 4.0:
                            started = "ball let go"
                if started is None and t >= args.wait:
                    print(f"No start in {args.wait:g} s, control NOT started.", flush=True)
                    break
            # ---- control
            if started:
                print(f"Control starting: {started}. Running {args.seconds:g} s. Log: {log_path}", flush=True)
                _, last_ns, seq = camera.read(seq)
                t_start = time.monotonic()
                last_print = 0.0
                while time.monotonic() - t_start < args.seconds:
                    frame, ns, seq = camera.read(seq)
                    dt = (ns - last_ns) / 1e9
                    last_ns = ns
                    t = time.monotonic() - t_start
                    d = detector.detect(frame)
                    pos = None if d is None else (d.plate_x_mm, d.plate_y_mm)
                    if args.mode == "drop" and d is not None and d.radius_px < AIR_RADIUS_PX:
                        pos = None          # bounced up: not on the plate
                    roll, pitch = bal.step(t, pos, dt)
                    pulses = tilt_to_pulses(config, roll, pitch)
                    sent = {ch: controller.clamp(ch, p) for ch, p in pulses.items()}
                    for ch, p in sent.items():
                        for _try in range(3):
                            try:
                                controller.set_pulse(ch, p)
                                break
                            except OSError:
                                time.sleep(0.002)
                        else:
                            time.sleep(0.005)  # free mode: skip this write, never stop
                    was_clamped = sent != pulses
                    clamped += was_clamped
                    e = bal.est
                    rows.append((t, pos is not None, None if pos is None else pos[0],
                                 None if pos is None else pos[1], roll, pitch, bal.state))
                    w.writerow([f"{t:.4f}", "run", bal.state, int(pos is not None),
                                "" if pos is None else f"{pos[0]:.2f}", "" if pos is None else f"{pos[1]:.2f}",
                                "" if d is None else f"{d.radius_px:.1f}",
                                f"{e.ex.x:.2f}", f"{e.ey.x:.2f}", f"{e.ex.v:.1f}", f"{e.ey.v:.1f}",
                                f"{roll:.3f}", f"{pitch:.3f}", *(f"{sent[ch]:.0f}" for ch in sorted(sent)),
                                int(was_clamped)])
                    if t - last_print >= 1.0:
                        last_print = t
                        where = "not seen" if pos is None else f"right {pos[0]:+6.1f} front {pos[1]:+6.1f} mm"
                        print(f"{t:5.1f}s {bal.state:7s} {where}  tilt roll {roll:+.2f} pitch {pitch:+.2f}",
                              flush=True)
        # ---- end: level slowly, signal left on
        while abs(bal.ctl.roll) > 0.001 or abs(bal.ctl.pitch) > 0.001:
            r, p = bal.ctl.step_towards(0.0, 0.0, 0.02)
            for ch, pulse in tilt_to_pulses(config, r, p).items():
                controller.set_pulse(ch, controller.clamp(ch, pulse))
            time.sleep(0.02)
        for ch in controller.servos:
            controller.center(ch)
        if rows:
            m = metrics(rows)
            print(f"Finished level, signal LEFT ON. In view {m['in_view_pct']:.0f}%, mean distance "
                  f"{m['mean_dist_mm']:.1f} mm, settle (within {SETTLE_MM:g} mm and stays) "
                  f"{'never' if m['settle_s'] is None else f'{m['settle_s']:.2f} s'}, max distance after 3 s "
                  f"{m['max_after_3s_mm']:.1f} mm, peak tilt {m['max_tilt_deg']:.1f} deg, clamped {clamped}.",
                  flush=True)
            with open(log_path.replace(".csv", "_metrics.txt"), "w") as mf:
                mf.write(repr(dict(m, mode=args.mode, gains=gains, clamped=clamped)) + "\n")
        else:
            print("Finished level, signal LEFT ON. No control run.", flush=True)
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
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--mode", choices=("hold", "release", "drop", "free"), default="hold")
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--wait", type=float, default=300.0, help="longest wait for the start condition, s")
    parser.add_argument("--kp", type=float, default=DEFAULTS["kp"])
    parser.add_argument("--kd", type=float, default=DEFAULTS["kd"])
    parser.add_argument("--ki", type=float, default=DEFAULTS["ki"])
    parser.add_argument("--max-tilt", type=float, help="at most control.max_tilt_deg")
    parser.add_argument("--log")
    parser.add_argument("--rot-deg", type=float, default=0.0)
    parser.add_argument("--roll-bias", type=float, default=0.0)
    parser.add_argument("--pitch-bias", type=float, default=0.0)
    parser.add_argument("--stiction-deg", type=float, default=STICTION_MIN_DEG)
    parser.add_argument("--stiction-variant", choices=("A", "B", "C"), default="A")
    parser.add_argument("--mirror", default=None, help="HOST[:PORT] laptop for the digital shadow")
    parser.add_argument("--est-stuck-fix", action="store_true")
    parser.add_argument("--slope-trim", action="store_true")
    parser.add_argument("--hard-tilt-cap", action="store_true")
    parser.add_argument("--unstick-reset", action="store_true")
    parser.add_argument("--vector-slew", action="store_true")
    parser.add_argument("--input-guard", action="store_true")
    parser.add_argument("--simulate", action="store_true", help="run the simulated hardware steps, no hardware")
    parser.add_argument("--sweep", action="store_true", help="with --simulate: search gains")
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()
    globals()['STICTION_MIN_DEG'] = args.stiction_deg
    globals().update(STICTION_VARIANT=args.stiction_variant, UNSTICK_RESET=args.unstick_reset,
                     VECTOR_SLEW=args.vector_slew, INPUT_GUARD=args.input_guard)
    globals().update(EST_STUCK_FIX=args.est_stuck_fix, SLOPE_TRIM=args.slope_trim, HARD_TILT_CAP=args.hard_tilt_cap)
    _v4_setup(args)
    _mirror_setup(args)
    _abc_setup(args)
    if not 0 < args.seconds <= 300:
        sys.exit("--seconds must be above 0 and at most 300")
    if min(args.kp, args.kd, args.ki) < 0:
        sys.exit("gains must not be negative")
    gains = dict(kp=args.kp, kd=args.kd, ki=args.ki)
    if args.simulate:
        import yaml
        control = yaml.safe_load(open(args.config))["control"]
        max_tilt = min(args.max_tilt or control["max_tilt_deg"], control["max_tilt_deg"])
        if args.sweep:
            best = None
            for kp in (0.06, 0.08, 0.10, 0.12, 0.15):
                for kd in (0.03, 0.04, 0.055, 0.07, 0.09):
                    w = sim_suite(dict(kp=kp, kd=kd, ki=args.ki), max_tilt, control["slew_deg_per_s"],
                                  seeds=(1, 2, 3), verbose=False)
                    req = {k: v for k, v in w.items() if not k.startswith("hard")}
                    fell = sum(v["fell"] for v in req.values())
                    settles = [v["settle_max"] for v in req.values()]
                    score = (fell, sum(s is None for s in settles), max((s or 99) for s in settles))
                    print(f"kp {kp:.3f} kd {kd:.3f}: fell {fell}, not settled {score[1]}, worst settle "
                          f"{score[2]:.2f} s", flush=True)
                    if best is None or score < best[0]:
                        best = (score, kp, kd)
            print(f"Best: kp {best[1]} kd {best[2]} {best[0]}")
            return 0
        print(f"Simulated hardware steps, gains {gains}, tilt cap {max_tilt:g}, slew {control['slew_deg_per_s']}:")
        w = sim_suite(gains, max_tilt, control["slew_deg_per_s"])
        return 0 if all(v["fell"] == 0 for k, v in w.items() if not k.startswith("hard")) else 1
    signal.signal(signal.SIGTERM, raise_interrupt)
    signal.signal(signal.SIGHUP, raise_interrupt)
    return run_hardware(args, gains)



# ---------------------------------------------------------------- added by install_abc.py
_ABC_NOMINAL_DT_S = 1 / 56
_ABC_MAX_FALLBACK_DT_S = 0.1


def _abc_guard_inputs(bal, t, z, dt):
    """Valid inputs pass unchanged. An unusable sensor dt drops that frame's reading and moves the command with
    the loop's monotonic clock t (capped), so leveling continues. A non-finite reading is dropped."""
    last = getattr(bal, "_abc_guard_t", None)
    t_ok = isinstance(t, (int, float)) and math.isfinite(t)
    if t_ok:
        bal._abc_guard_t = t
    if z is not None and not (math.isfinite(z[0]) and math.isfinite(z[1])):
        z = None
    if isinstance(dt, (int, float)) and math.isfinite(dt) and dt > 0.0:
        return dt, z
    wall = t - last if (t_ok and last is not None) else float("nan")
    return (min(wall, _ABC_MAX_FALLBACK_DT_S) if (math.isfinite(wall) and wall > 0.0) else _ABC_NOMINAL_DT_S), None


def _abc_setup(args):
    wanted = [n for n, on in (("unstick_reset", args.unstick_reset), ("vector_slew", args.vector_slew),
                              ("input_guard", args.input_guard)) if on]
    missing = [n for n in wanted if n not in ABC_FEATURES]
    if missing:
        raise SystemExit(f"Refusing to run: requested {missing} but this file only has {list(ABC_FEATURES)}")
    import atexit, hashlib as _h, json as _j
    eff = dict(vars(args))
    eff.update({k: globals()[k] for k in ("STICTION_SLOW_MM_S", "STICTION_SLOW_B_MM_S", "STICTION_ZONE_MM",
                                           "STICTION_MIN_DEG", "UNSTICK_RESET", "VECTOR_SLEW", "INPUT_GUARD")
                if k in globals()})
    eff.update({k: globals()[k] for k in globals() if k.startswith(("UNSTICK_", "KI_", "INTEGRAL_", "RECOVER_",
                                                                     "SERVO_LAG", "CAMERA_LAT", "G_ROLL", "PLATE_GAIN"))})
    cfg_path = getattr(args, "config", "config.yaml")
    try:
        raw = open(cfg_path, "rb").read()
        eff["config_file"] = cfg_path
        eff["config_sha256"] = _h.sha256(raw).hexdigest()
        eff["config_text"] = raw.decode("utf-8", "replace")
    except OSError as exc:
        eff["config_file_error"] = str(exc)
    eff["note"] = "tilt cap in run_hardware = min(--max-tilt or control.max_tilt_deg, control.max_tilt_deg)"
    print("Effective settings:", _j.dumps({k: v for k, v in eff.items() if k != "config_text"}, default=str), flush=True)
    log = getattr(args, "log", None)
    if not log:
        return
    open(log.replace(".csv", "_config.txt"), "w").write(_j.dumps(eff, indent=1, default=str) + "\n")
    rows = []
    globals()["DIAG"] = rows
    cur = {}
    o_target, o_step = Controller.target, Controller.step_towards
    o_unstick = getattr(Balancer, "unstick", None)

    def target(self, x, y, vx, vy, dt):
        out = o_target(self, x, y, vx, vy, dt)
        f = getattr(self, "flags", {})
        cur.clear()
        cur.update(x=x, y=y, vx=vx, vy=vy, raw=f.get("raw", out), floor=int(f.get("floor", False)),
                   braking=int(f.get("braking", False)), blocked=int(f.get("blocked", False)), tanh=out, unstick=out)
        return out

    def unstick(self, *a):
        out = o_unstick(self, *a)
        cur["unstick"] = out
        cur["push"] = getattr(self, "push", 0.0)
        return out

    def step_towards(self, rt, pt, dt):
        out = o_step(self, rt, pt, dt)
        if cur:
            rows.append((round(time.monotonic(), 4), round(cur["x"], 2), round(cur["y"], 2), round(cur["vx"], 1),
                         round(cur["vy"], 1), *(round(v, 3) for v in cur["raw"]), *(round(v, 3) for v in cur["tanh"]),
                         *(round(v, 3) for v in cur["unstick"]), round(cur.get("push", 0.0), 3),
                         *(round(v, 3) for v in out), cur["braking"], cur["floor"], cur["blocked"]))
            cur.clear()
        return out

    Controller.target, Controller.step_towards = target, step_towards
    if o_unstick is not None:
        Balancer.unstick = unstick

    def report():
        n = max(1, len(rows))
        fl = sum(r[-2] for r in rows)
        ov = sum(r[-2] and r[-3] for r in rows)
        bl = sum(r[-1] for r in rows)
        print(f"Variant {STICTION_VARIANT}: control steps {len(rows)}, floor {100*fl/n:.1f}%, "
              f"braking replaced {100*ov/n:.1f}%, floor blocked {100*bl/n:.1f}%", flush=True)
        with open(log.replace(".csv", "_diag.csv"), "w") as f:
            f.write("mono_s,pred_x,pred_y,pred_vx,pred_vy,pid_roll,pid_pitch,tanh_roll,tanh_pitch,unstick_roll,"
                    "unstick_pitch,push,slew_roll,slew_pitch,braking,floor,blocked\n")
            for r in rows:
                f.write(",".join(str(v) for v in r) + "\n")
    atexit.register(report)


def _v4_setup(args):
    import atexit
    print(f"v4 options: est_stuck_fix={EST_STUCK_FIX} slope_trim={SLOPE_TRIM} hard_tilt_cap={HARD_TILT_CAP}", flush=True)
    def report():
        c = _V4["ctl"]
        parts = []
        if EST_STUCK_FIX:
            parts.append(f"ball seen not moving {100 * _V4['stuck'] / max(1, _V4['frames']):.1f}% of frames")
        if SLOPE_TRIM and c is not None:
            parts.append(f"learned slope trim roll {c.trim_x:+.2f} pitch {c.trim_y:+.2f} deg")
        if parts:
            print("v4: " + ", ".join(parts), flush=True)
    atexit.register(report)


def _mirror_setup(args):
    target = getattr(args, "mirror", None)
    if not target:
        return
    import socket as _socket
    host, _, port = target.partition(":")
    port = int(port or 5005)
    sock = _socket.socket(_socket.AF_INET, _socket.SOCK_DGRAM)
    sock.setblocking(False)
    o_step = Balancer.step

    def step(self, t, z, dt):
        out = o_step(self, t, z, dt)
        try:
            zx = "" if z is None else "%.2f" % z[0]
            zy = "" if z is None else "%.2f" % z[1]
            sock.sendto(("%.4f,%s,%s,%.4f,%.4f,%s" % (t, zx, zy, out[0], out[1], self.state)).encode(), (host, port))
        except Exception:
            pass                      # the display must never disturb the control loop
        return out

    Balancer.step = step
    print(f"mirror: sending state to {host}:{port} (one-way UDP, display only)", flush=True)

if __name__ == "__main__":
    sys.exit(main())
