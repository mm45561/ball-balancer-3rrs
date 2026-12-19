"""MuJoCo twin, closed loop: the robot's own Balancer (bbf_v2.py, December 8 base) drives the simulated mechanism.
Camera: ball position in the base frame, 25 ms latency, Gaussian noise (ASSUMED 0.3 mm), frames at 56 Hz.
Servo: commanded tilt -> kinematics.arm_angles -> dead time (ASSUMED 69 ms; with the ~6 ms servo stage this gives the documented ~75 ms) -> MuJoCo position servo (lag ~ servo_kp).
Rolling resistance from the breakaway tilt: tan(theta) = mu_roll / r. MuJoCo friction has no static > dynamic
difference, so stick-slip is NOT reproduced. Simulation only: nothing here is a robot measurement."""
import math, random, collections, statistics as st
import numpy as np, mujoco
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import twin_model as T, kinematics as K, bbf_v2 as B

ARMS = {ch: dict(x=u[0], y=u[1], direction=1) for ch, u in T.ARMS.items()}
FRAME_DT = 1 / 56
STICK_SPEED_M_S = 0.005     # crude static-friction model: below this ball speed and tilt, the ball is held


def rolling_from_breakaway(deg):
    return math.tan(math.radians(deg)) * T.BALL_R_MM * 1e-3


class Twin:
    def __init__(self, x0, y0, vx0=0.0, vy0=0.0, seed=1, variant="C", fixes=(), breakaway_deg=1.0,
                 noise_mm=0.3, cam_latency_s=0.025, servo_dead_s=0.069, gains=(0.08, 0.05, 0.04), floor_deg=2.5,
                 params=None, record=False, static_deg=None, slope_deg=0.0, slope_dir_deg=0.0, trim=False):
        p = dict(params or {})
        p.setdefault("ball_friction", (0.6, 0.002, rolling_from_breakaway(breakaway_deg)))
        self.m = mujoco.MjModel.from_xml_string(T.build_xml((x0, y0), p, slope_deg, slope_dir_deg))
        self.d = mujoco.MjData(self.m)
        self.ball = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "ball")
        self.plate = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, "plate")
        bq = self.m.jnt_dofadr[mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_JOINT, "ball_free")]
        r = T.BALL_R_MM * 1e-3
        self.d.qvel[bq:bq + 6] = [vx0 * 1e-3, vy0 * 1e-3, 0, -vy0 * 1e-3 / r, vx0 * 1e-3 / r, 0]
        B.STICTION_MIN_DEG = floor_deg; B.STICTION_VARIANT = variant
        B.UNSTICK_RESET = "unstick_reset" in fixes; B.VECTOR_SLEW = "vector_slew" in fixes; B.INPUT_GUARD = "input_guard" in fixes
        B.SLOPE_TRIM = trim
        B.G_ROLL = 9810 * 0.6
        kp, kd, ki = gains
        self.bal = B.Balancer(dict(kp=kp, kd=kd, ki=ki), 6.0, 80.0)
        self.rng = random.Random(seed)
        self.noise, self.lat, self.dead = noise_mm, cam_latency_s, servo_dead_s
        self.hist = collections.deque()          # (t, x_mm, y_mm) true ball positions for the delayed camera
        self.cmds = collections.deque([(-1.0, {ch: 0.0 for ch in T.ARMS})])
        self.rows = [] if record else None
        self.static_deg = static_deg      # optional crude static friction (stick) on top of MuJoCo rolling resistance
        self.bd = bq
        self.frames = []

    def ball_xy(self):
        p = self.d.xpos[self.ball] * 1000
        return p[0], p[1], p[2]

    def off(self):
        x, y, z = self.ball_xy()
        top = (T.GEOM["plate_height_mm"] + T.SOCKET_BELOW_UNDERSIDE_MM + T.ACRYLIC_T_MM)
        return math.hypot(x, y) > T.DISC_R_MM + 2 or z < top - 5

    def run(self, seconds=12.0, step_cb=None):
        m, d = self.m, self.d
        step = m.opt.timestep
        next_frame = 0.0
        t = 0.0
        while t < seconds:
            if t >= next_frame - 1e-12:
                next_frame += FRAME_DT
                # camera: the image taken cam_latency ago
                while len(self.hist) > 1 and self.hist[1][0] <= t - self.lat:
                    self.hist.popleft()
                z = None
                if self.hist and self.hist[0][0] <= t - self.lat + 1e-9:
                    _, hx, hy = self.hist[0]
                    if math.hypot(hx, hy) <= B.VIEW_RADIUS_MM:
                        z = (hx + self.rng.gauss(0, self.noise), hy + self.rng.gauss(0, self.noise))
                roll, pitch = self.bal.step(t, z, FRAME_DT)
                ang = K.arm_angles(T.GEOM, ARMS, roll, pitch)
                self.cmds.append((t, {ch: math.radians(ang[ch] - T.GEOM["home_arm_deg"]) for ch in T.ARMS}))
                bx, by, _ = self.ball_xy()
                self.frames.append((t, bx, by, roll, pitch, self.bal.state))
            while len(self.cmds) > 1 and self.cmds[1][0] <= t - self.dead:
                self.cmds.popleft()
            for i, ch in enumerate(T.ARMS):
                d.ctrl[i] = self.cmds[0][1][ch]
            mujoco.mj_step(m, d)
            t += step
            if self.static_deg is not None:
                v = d.qvel[self.bd:self.bd + 3]
                n = d.xmat[self.plate].reshape(3, 3)[:, 2]
                g = -m.opt.gravity / np.linalg.norm(m.opt.gravity)      # 'up' as gravity sees it (slope aware)
                tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(n @ g)))))
                if math.hypot(v[0], v[1]) < STICK_SPEED_M_S and tilt < self.static_deg:
                    d.qvel[self.bd:self.bd + 6] = 0.0
            bx, by, _ = self.ball_xy()
            self.hist.append((t, bx, by))
            if step_cb is not None:
                step_cb(t)
            if self.off():
                return True
        return False


def metrics(frames, seconds):
    enter = settled = None; late = []
    for t, x, y, r, p, s in frames:
        dd = math.hypot(x, y)
        if dd >= 5: enter = None
        elif enter is None: enter = t
        elif t - enter >= 1.0 and settled is None: settled = enter
        if t >= 3: late.append(dd)
    return dict(settled=settled, late_mean=st.mean(late) if late else float("nan"),
                late_max=max(late) if late else float("nan"))
