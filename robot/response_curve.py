import csv, sys, math
import numpy as np

LAG, HALF = 0.10, 0.15
S = []   # ax, ay, roll_delayed, pitch_delayed, x, y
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
        if math.hypot(cx[1], cy[1]) < 30 or math.hypot(cx[0], cy[0]) > 40:
            continue
        j = np.searchsorted(ct, t0 - LAG)
        if j <= 0 or j >= len(ct) or abs(ct[j] - (t0 - LAG)) > 0.05:
            continue
        S.append((cx[2], cy[2], cr[j], cp[j], cx[0], cy[0]))
S = np.array(S)
print(f"usable samples: {len(S)}. Perfect plate + hollow ball would give about -100 mm/s^2 per degree in every row.")
for name, col, ax_i, pos_i, posname in (("PITCH", 3, 1, 5, "y"), ("ROLL", 2, 0, 4, "x")):
    print(f"\n{name} command (deg, delayed 0.1 s) -> ball acceleration along its own axis")
    print(f"  command_bin     n   mean_acc  acc_per_deg | acc_per_deg when {posname}<0 (n) | when {posname}>0 (n)")
    for lo in np.arange(-3.5, 3.5, 1.0):
        hi = lo + 1.0
        s = S[(S[:, col] >= lo) & (S[:, col] < hi)]
        if len(s) < 40:
            continue
        mc = s[:, col].mean()
        row = f"  {lo:+.1f}..{hi:+.1f}  {len(s):5d}  {s[:, ax_i].mean():+8.0f}  {s[:, ax_i].mean() / mc if abs(mc) > 0.2 else float('nan'):+10.0f}  |"
        for sgn in (-1, 1):
            q = s[(s[:, pos_i] * sgn) > 0]
            row += f"  {q[:, ax_i].mean() / mc if len(q) >= 25 and abs(mc) > 0.2 else float('nan'):+8.0f} ({len(q):4d})  |"
        print(row)
