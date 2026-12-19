import csv, sys, math
rows = []
with open(sys.argv[1]) as f:
    for r in csv.DictReader(f):
        if r["phase"] == "run" and r["found"] == "1":
            rows.append((float(r["t_s"]), float(r["right_mm"]), float(r["front_mm"])))
eps, cur = [], []
for p in rows:
    if cur and p[0] - cur[-1][0] > 1.0:
        eps.append(cur)
        cur = []
    cur.append(p)
if cur:
    eps.append(cur)
eps = [e for e in eps if e[-1][0] - e[0][0] >= 0.3]
caught = 0
print("  #  start_s  lasted_s  last2s_mean_mm  last_seen_mm  verdict")
for i, e in enumerate(eps, 1):
    dur = e[-1][0] - e[0][0]
    last2 = [math.hypot(x, y) for t, x, y in e if t >= e[-1][0] - 2.0]
    m2 = sum(last2) / len(last2)
    lx, ly = e[-1][1], e[-1][2]
    ld = math.hypot(lx, ly)
    if dur >= 5 and m2 < 12:
        v = "CAUGHT (stayed and centred)"
        caught += 1
    elif dur >= 5:
        v = "stayed on plate but not centred"
    elif ld > 35:
        v = "LOST at the edge (fell off)"
    else:
        v = "lost near the centre (hand or hidden?)"
    print(f"{i:3d}  {e[0][0]:7.1f}  {dur:8.1f}  {m2:14.1f}  {ld:12.1f}  {v}")
print(f"Caught {caught} of {len(eps)} appearances of the ball")
