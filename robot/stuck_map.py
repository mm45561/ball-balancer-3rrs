import csv, sys, math
from collections import defaultdict

CELL = 10.0
WIN = 0.4          # look 0.4 s before and after each sample
STILL_MM = 5.0     # stuck = the ball stays inside a 5 mm box for 0.8 s ...
MIN_DIST = 10.0    # ... while 10+ mm from the centre ...
MIN_TILT = 1.5     # ... and the plate is really tilted (1.5+ deg) trying to move it
tot, stuck = defaultdict(float), defaultdict(float)
sx, sy = defaultdict(float), defaultdict(float)
episodes = defaultdict(set)
all_off, all_stuck = 0.0, 0.0
for path in sys.argv[1:]:
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            if r.get("phase", "run") != "run" or r["found"] != "1" or r.get("roll_deg", "") == "":
                continue
            rows.append((float(r["t_s"]), float(r["right_mm"]), float(r["front_mm"]),
                         math.hypot(float(r["roll_deg"]), float(r["pitch_deg"]))))
    lo = 0
    for i, (t, x, y, _) in enumerate(rows):
        if i == 0:
            continue
        dt = min(t - rows[i - 1][0], 0.1)
        if math.hypot(x, y) < MIN_DIST:
            continue
        key = (round(x / CELL), round(y / CELL))
        tot[key] += dt
        all_off += dt
        while rows[lo][0] < t - WIN:
            lo += 1
        hi = i
        while hi + 1 < len(rows) and rows[hi + 1][0] <= t + WIN:
            hi += 1
        w = rows[lo:hi + 1]
        if w[0][0] > t - 0.8 * WIN or w[-1][0] < t + 0.8 * WIN:
            continue
        if any(w[k + 1][0] - w[k][0] > 0.2 for k in range(len(w) - 1)):
            continue
        if max(p[1] for p in w) - min(p[1] for p in w) < STILL_MM and max(p[2] for p in w) - min(p[2] for p in w) < STILL_MM \
                and sum(p[3] for p in w) / len(w) >= MIN_TILT:
            stuck[key] += dt
            sx[key] += x * dt
            sy[key] += y * dt
            all_stuck += dt
            episodes[key].add((path.split("/")[-1], int(t // 3)))
print(f"time with the ball 10+ mm from the centre: {all_off:.0f} s; of that, stuck (still while the plate is tilted 1.5+ deg): {all_stuck:.0f} s ({100 * all_stuck / max(all_off, 1e-9):.0f}%)")
print("worst places (cell = 10 mm square):")
print("  centre_x  centre_y   stuck_s  time_in_cell_s  stuck%  runs/episodes")
rank = sorted(stuck, key=lambda k: -stuck[k])[:10]
for k in rank:
    files = len({e[0] for e in episodes[k]})
    print(f"  {sx[k] / stuck[k]:+8.1f}  {sy[k] / stuck[k]:+8.1f}  {stuck[k]:8.1f}  {tot[k]:14.1f}  {100 * stuck[k] / max(tot[k], 1e-9):5.0f}%  {files} files / {len(episodes[k])} blocks")
