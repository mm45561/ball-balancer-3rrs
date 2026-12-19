"""MuJoCo digital twin of the 3-RRS ball balancer, closed loop with the robot's own controller (simulation only).
    pip install mujoco numpy
    python3 run_twin.py                      # controller A, 120 s, opens the MuJoCo viewer
    python3 run_twin.py --slope 2            # the whole robot on a 2 deg slope
    python3 run_twin.py --variant C          # other stiction variant
Keyboard in the viewer window: arrow keys push the ball (like the stick), P toggles automatic random pushes,
B puts the ball back near the centre. By default the twin uses the friction and slope measured on 16 Dec
(--ideal turns them off). If the ball falls off, it is put back automatically."""
import argparse, math, time
import mujoco, mujoco.viewer
import twin_loop as L

p = argparse.ArgumentParser()
p.add_argument("--variant", default="A", choices=("A", "B", "C"))
p.add_argument("--seconds", type=float, default=120.0)
p.add_argument("--slope", type=float, default=0.0, help="surface slope in degrees")
p.add_argument("--slope-dir", type=float, default=90.0, help="direction the surface goes down: 0 right, 90 front")
p.add_argument("--start", type=float, nargs=2, default=(-20.0, 15.0), metavar=("X_MM", "Y_MM"))
p.add_argument("--no-viewer", action="store_true", help="run without a window (for a quick check)")
p.add_argument("--ideal", action="store_true", help="no stiction and no slope (old ideal twin)")
p.add_argument("--auto-push", action="store_true", help="start with random pushes every few seconds")
a = p.parse_args()

# measured on 16 Dec: ball sticks below about 2.5 deg, about 1 deg residual slope towards the front
STATIC, ROLLING, SLOPE = (None, 1.0, a.slope) if a.ideal else (2.5, 1.0, a.slope if a.slope else 1.0)

def make():
    return L.Twin(a.start[0], a.start[1], variant=a.variant, breakaway_deg=ROLLING, static_deg=STATIC,
                  slope_deg=SLOPE, slope_dir_deg=a.slope_dir)

import random
keys = {"push": None, "back": False, "auto": a.auto_push, "next_auto": 4.0}
PUSH_MM_S = 180.0
def on_key(code):
    d = {262: (1, 0), 263: (-1, 0), 265: (0, 1), 264: (0, -1)}      # right, left, up = front, down = back
    if code in d:
        keys["push"] = d[code]
    elif code == ord("B"):
        keys["back"] = True
    elif code == ord("P"):
        keys["auto"] = not keys["auto"]
        print("automatic pushes", "ON" if keys["auto"] else "OFF", flush=True)

def apply_keys(t):
    bq = tw.m.jnt_dofadr[mujoco.mj_name2id(tw.m, mujoco.mjtObj.mjOBJ_JOINT, "ball_free")]
    pq = tw.m.jnt_qposadr[mujoco.mj_name2id(tw.m, mujoco.mjtObj.mjOBJ_JOINT, "ball_free")]
    if keys["auto"] and t >= keys["next_auto"]:
        ang = random.uniform(0, 2 * math.pi)
        keys["push"] = (math.cos(ang), math.sin(ang))
        keys["next_auto"] = t + random.uniform(4.0, 7.0)
    if keys["push"] is not None:
        ux, uy = keys["push"]; keys["push"] = None
        r = 0.0125
        tw.d.qvel[bq:bq + 6] += [ux * PUSH_MM_S / 1000, uy * PUSH_MM_S / 1000, 0, -uy * PUSH_MM_S / 1000 / r, ux * PUSH_MM_S / 1000 / r, 0]
        print(f"push {PUSH_MM_S:.0f} mm/s towards ({ux:+.2f}, {uy:+.2f})", flush=True)
    if keys["back"]:
        keys["back"] = False
        tw.d.qpos[pq:pq + 2] = [random.uniform(-0.015, 0.015), random.uniform(-0.015, 0.015)]
        tw.d.qvel[bq:bq + 6] = 0

tw = make()
viewer = None if a.no_viewer else mujoco.viewer.launch_passive(tw.m, tw.d, key_callback=on_key)
print("twin:", "IDEAL (no friction, no slope)" if a.ideal else f"measured friction (sticks below {STATIC} deg) and {SLOPE:.1f} deg slope",
      "| arrows push the ball, P automatic pushes, B ball back", flush=True)
if viewer is not None:
    viewer.cam.lookat[:] = (0, 0, 0.05); viewer.cam.distance = 0.50; viewer.cam.elevation = -30; viewer.cam.azimuth = 135
wall0 = time.time()
sim0 = [0.0]
last_print = [0.0]

def cb(t):
    apply_keys(sim0[0] + t)
    if viewer is None:
        return
    if not viewer.is_running():
        raise KeyboardInterrupt
    if int(round(t / tw.m.opt.timestep)) % 32 == 0:          # about 60 screen updates per second
        viewer.sync()
        lag = (sim0[0] + t) - (time.time() - wall0)          # keep real time
        if lag > 0:
            time.sleep(lag)
    if t - last_print[0] >= 1.0:
        last_print[0] = t
        x, y, _ = tw.ball_xy()
        r_, p_ = tw.frames[-1][3:5] if tw.frames else (0.0, 0.0)
        print(f"{sim0[0] + t:6.1f} s  ball {math.hypot(x, y):5.1f} mm from centre  tilt roll {r_:+.2f} pitch {p_:+.2f}  {tw.bal.state}", flush=True)

try:
    remaining = a.seconds
    while remaining > 0:
        off = tw.run(remaining, step_cb=cb)
        ran = tw.frames[-1][0] if tw.frames else 0.0
        remaining -= ran
        if not off:
            break
        print("ball fell off: putting it back", flush=True)
        sim0[0] += ran
        tw = make()
        if viewer is not None:                               # reopen the window on the fresh simulation
            viewer.close(); viewer = mujoco.viewer.launch_passive(tw.m, tw.d, key_callback=on_key)
            viewer.cam.lookat[:] = (0, 0, 0.05); viewer.cam.distance = 0.50; viewer.cam.elevation = -30; viewer.cam.azimuth = 135
        last_print[0] = 0.0
except KeyboardInterrupt:
    pass
fr = [f for f in tw.frames if f[0] >= 3]
if fr:
    print(f"mean distance after 3 s: {sum(math.hypot(f[1], f[2]) for f in fr) / len(fr):.2f} mm (simulation)")
print("done", flush=True)
# Closing the MuJoCo window from Python can crash some Linux graphics drivers at exit ("Segmentation fault"),
# after the run is already finished. Leave immediately instead; the window closes with the process.
import os, sys
sys.stdout.flush()
os._exit(0)
