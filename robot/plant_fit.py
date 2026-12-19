import csv, sys, math
import numpy as np

LAG = 0.10          # s from a command in the log to the ball acceleration seen in the log (servo 0.075 + camera 0.025)
HALF = 0.15         # fit a parabola to the ball track over +-0.15 s around each sample
samples = []        # (ax, ay, roll_delayed, pitch_delayed, x, y, speed)
for path in sys.argv[1:]:
    seen, c = [], []
    with open(path) as f:
        for r in csv.DictReader(f):
            if r.get("phase", "run") != "run" or r.get("roll_deg", "") == "":
                continue
            t = float(r["t_s"])
            c.append((t, float(r["roll_deg"]), float(r["pitch_deg"])))
            if r["found"] == "1":
                seen.append((t, float(r["right_mm"]), float(r["front_mm"])))
    if len(seen) < 20 or not c:
        continue
    ct = np.array([q[0] for q in c]); cr = np.array([q[1] for q in c]); cp = np.array([q[2] for q in c])
    st = np.array([q[0] for q in seen]); sx = np.array([q[1] for q in seen]); sy = np.array([q[2] for q in seen])
    for i in range(0, len(seen), 2):
        t0 = st[i]
        m = np.abs(st - t0) <= HALF
        if m.sum() < 8 or st[m].min() > t0 - 0.8 * HALF or st[m].max() < t0 + 0.8 * HALF or np.diff(st[m]).max() > 0.1:
            continue
        tt = st[m] - t0
        A = np.stack([np.ones_like(tt), tt, 0.5 * tt ** 2], axis=1)
        cx, *_ = np.linalg.lstsq(A, sx[m], rcond=None)
        cy, *_ = np.linalg.lstsq(A, sy[m], rcond=None)
        speed = math.hypot(cx[1], cy[1])
        if speed < 30 or math.hypot(cx[0], cy[0]) > 40:
            continue
        j = np.searchsorted(ct, t0 - LAG)
        if j <= 0 or j >= len(ct) or abs(ct[j] - (t0 - LAG)) > 0.05:
            continue
        samples.append((cx[2], cy[2], cr[j], cp[j], cx[0], cy[0], speed))
S = np.array(samples)
if len(S) < 200:
    print(f"only {len(S)} usable samples (need 200+), too few")
    sys.exit()
D = np.stack([S[:, 2], S[:, 3], np.ones(len(S))], axis=1)
bx, *_ = np.linalg.lstsq(D, S[:, 0], rcond=None)
by, *_ = np.linalg.lstsq(D, S[:, 1], rcond=None)
M = np.array([[bx[0], bx[1]], [by[0], by[1]]])
g_expected = 9810 * 5 / 7 * 0.94 * math.pi / 180
eps = math.degrees(math.atan2(M[0, 1] - M[1, 0], -(M[0, 0] + M[1, 1])))
g_fit = math.hypot(M[0, 0] + M[1, 1], M[0, 1] - M[1, 0]) / 2
print(f"usable samples: {len(S)} (ball moving 30+ mm/s, within 40 mm of the centre)")
print(f"expected if the calibration is perfect: ax = -{g_expected:.0f} * roll, ay = -{g_expected:.0f} * pitch  (mm/s^2 per degree, solid ball)")
print(f"fitted:  ax = {M[0, 0]:+.0f} * roll {M[0, 1]:+.0f} * pitch {bx[2]:+.0f}")
print(f"         ay = {M[1, 0]:+.0f} * roll {M[1, 1]:+.0f} * pitch {by[2]:+.0f}")
print(f"gain of the plate response: {g_fit:.0f} mm/s^2 per degree ({100 * g_fit / g_expected:.0f}% of a solid ball on a perfect plate)")
print(f"direction error of the plate response: {eps:+.1f} deg  ->  rot-deg that would remove it: {285 + eps:.1f} (now 285)")
print(f"constant push on the ball (fixed slope + bias): ax {bx[2]:+.0f}, ay {by[2]:+.0f} mm/s^2 = {bx[2] / g_expected:+.2f} deg, {by[2] / g_expected:+.2f} deg of tilt")
for name, col, k in (("roll", 2, 0), ("pitch", 3, 1)):
    for sign, lab in ((-1, "negative"), (1, "positive")):
        s = S[(S[:, col] * sign) > 0.3]
        if len(s) > 100:
            g, c0 = np.polyfit(s[:, col], s[:, k], 1)
            print(f"  {name} {lab:8s}: {g:+6.0f} mm/s^2 per degree on its own axis ({len(s)} samples)")
