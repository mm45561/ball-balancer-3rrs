"""Digital shadow: the MuJoCo twin shows what the REAL robot is doing. Display only; nothing is sent to the robot.

    ~/mujoco_env/bin/python shadow_twin.py --replay ~/Downloads/hold_A_1216_230619.csv     # a recorded run
    ~/mujoco_env/bin/python shadow_twin.py --live                                        # live, from --mirror

Put this file inside the twin folder (next to twin_model.py and kinematics.py), e.g.
~/Downloads/Mujoco/rrs_twin_mujoco_v4/... and run it from there.

The plate follows the controller's tilt command through the real inverse kinematics; the ball is placed where the
camera saw it (it is not simulated). When the camera does not see the ball, the ball is shown greyed at its last place.
"""
import argparse, csv, math, os, socket, sys, time
import numpy as np
import mujoco, mujoco.viewer

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    import twin_model as T
    import kinematics as K
    _missing = [n for n in ("ARMS", "GEOM", "build_xml", "SOCKET_BELOW_UNDERSIDE_MM", "ACRYLIC_T_MM", "BALL_R_MM")
                if not hasattr(T, n)] + ([] if hasattr(K, "arm_angles") else ["kinematics.arm_angles"])
except ImportError as e:
    _missing = [str(e)]
if _missing:
    sys.exit("SHADOW_NOT_COMPATIBLE with the twin in this folder. Missing: " + ", ".join(_missing)
             + "\nPut shadow_twin.py in the v3 twin folder (rrs_twin_mujoco) instead.")

ARMS = {ch: dict(x=u[0], y=u[1], direction=1) for ch, u in T.ARMS.items()}


def build():
    m = mujoco.MjModel.from_xml_string(T.build_xml((0.0, 0.0)))
    d = mujoco.MjData(m)
    jid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)
    bid = lambda n: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
    ball_j = jid("ball_free")
    if ball_j < 0 or bid("plate") < 0 or any(jid(f"servo{ch}") < 0 for ch in T.ARMS):
        sys.exit("This twin model does not have the expected names (ball_free, plate, servo4/5/6).")
    # the ball is placed, not simulated: no contacts for it
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == bid("ball"):
            m.geom_contype[g] = 0; m.geom_conaffinity[g] = 0
            ball_geom = g
    return m, d, m.jnt_qposadr[ball_j], m.jnt_dofadr[ball_j], bid("plate"), ball_geom


def plate_top_z(d, plate, x, y):
    """Height of the ball centre resting on the tilted acrylic top at world (x, y) in metres."""
    p0 = d.xpos[plate]; R = d.xmat[plate].reshape(3, 3); n = R[:, 2]
    top = p0 + n * (T.SOCKET_BELOW_UNDERSIDE_MM + T.ACRYLIC_T_MM) * 1e-3
    # point P = (x, y, z) with (P - top) . n = r  ->  z
    r = T.BALL_R_MM * 1e-3
    return top[2] + (r - (x - top[0]) * n[0] - (y - top[1]) * n[1]) / n[2]


def records_from_csv(path):
    with open(path) as f:
        for row in csv.DictReader(f):
            if row["phase"] != "run":
                continue
            seen = row["found"] == "1" and row["right_mm"] != ""
            yield (float(row["t_s"]), float(row["right_mm"]) if seen else None, float(row["front_mm"]) if seen else None,
                   float(row["roll_deg"]), float(row["pitch_deg"]), row["state"])


def records_from_udp(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", port)); s.settimeout(0.5)
    print(f"listening on UDP port {port} ...", flush=True)
    while True:
        try:
            data, _ = s.recvfrom(256)
        except socket.timeout:
            yield None
            continue
        s.setblocking(False)                # if the laptop fell behind, jump to the newest message
        try:
            while True:
                data, _ = s.recvfrom(256)
        except (BlockingIOError, OSError):
            pass
        s.settimeout(0.5)
        try:
            t, x, y, r, p, st = data.decode().split(",")
            yield (float(t), float(x) if x else None, float(y) if y else None, float(r), float(p), st)
        except ValueError:
            continue


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--replay", metavar="CSV"); g.add_argument("--live", action="store_true")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed")
    ap.add_argument("--no-viewer", action="store_true")
    a = ap.parse_args()
    m, d, bq, bd, plate, ball_geom = build()
    rgba_seen = m.geom_rgba[ball_geom].copy(); rgba_lost = np.array([0.6, 0.6, 0.6, 0.5])
    viewer = None if a.no_viewer else mujoco.viewer.launch_passive(m, d)
    if viewer is not None:
        viewer.cam.lookat[:] = (0, 0, 0.10); viewer.cam.distance = 0.45; viewer.cam.elevation = -30; viewer.cam.azimuth = 135
    src = records_from_csv(a.replay) if a.replay else records_from_udp(a.port)
    last_xy = (0.0, 0.0); t0_rec = None; t0_wall = time.time(); n = 0; last_print = -1.0
    for rec in src:
        if viewer is not None and not viewer.is_running():
            break
        if rec is None:                     # live, nothing received for 0.5 s
            if viewer is not None:
                viewer.sync()
            continue
        t, x, y, roll, pitch, state = rec
        n += 1
        if a.replay:                        # keep the recorded timing
            if t0_rec is None:
                t0_rec, t0_wall = t, time.time()
            wait = (t - t0_rec) / a.speed - (time.time() - t0_wall)
            if wait > 0 and viewer is not None:
                time.sleep(wait)
        try:
            ang = K.arm_angles(T.GEOM, ARMS, roll, pitch)
        except Exception:
            continue
        for i, ch in enumerate(T.ARMS):
            d.ctrl[i] = math.radians(ang[ch] - T.GEOM["home_arm_deg"])
        seen = x is not None
        if seen:
            last_xy = (x, y)
        for _ in range(36):                 # about one camera frame of physics so the linkage follows
            mujoco.mj_step(m, d)
            bx, by = last_xy[0] * 1e-3, last_xy[1] * 1e-3
            d.qpos[bq:bq + 3] = (bx, by, plate_top_z(d, plate, bx, by))
            d.qpos[bq + 3:bq + 7] = (1, 0, 0, 0); d.qvel[bd:bd + 6] = 0
        m.geom_rgba[ball_geom] = rgba_seen if seen else rgba_lost
        if viewer is not None:
            viewer.sync()
        if t - last_print >= 1.0:
            last_print = t
            dist = math.hypot(*last_xy)
            print(f"{t:6.1f} s  ball {dist:5.1f} mm {'seen' if seen else 'NOT SEEN'}  tilt roll {roll:+.2f} pitch {pitch:+.2f}  {state}", flush=True)
        if a.no_viewer and a.live and n >= 200:
            break
    print(f"records shown: {n}", flush=True)
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
