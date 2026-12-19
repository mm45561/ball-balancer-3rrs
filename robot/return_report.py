import csv, sys, math, statistics

def load(path):
    seen, t_end = [], 0.0
    with open(path) as f:
        for r in csv.DictReader(f):
            if r.get("phase", "run") != "run":
                continue
            t = float(r["t_s"])
            t_end = max(t_end, t)
            if r["found"] == "1":
                seen.append((t, float(r["right_mm"]), float(r["front_mm"])))
    return seen, t_end

def velocities(seen):
    out = []
    for i, (t, x, y) in enumerate(seen):
        pts = [p for p in seen[max(0, i - 4):i + 5] if abs(p[0] - t) <= 0.09]
        if len(pts) < 4:
            out.append(None)
            continue
        tm = sum(p[0] for p in pts) / len(pts)
        den = sum((p[0] - tm) ** 2 for p in pts)
        if den < 1e-9:
            out.append(None)
            continue
        out.append((sum((p[0] - tm) * p[1] for p in pts) / den, sum((p[0] - tm) * p[2] for p in pts) / den))
    return out

def first_centre(pts, t_from):
    for p in pts:
        if p[0] >= t_from and math.hypot(p[1], p[2]) < 10:
            win = [q for q in pts if p[0] <= q[0] <= p[0] + 0.5]
            if all(math.hypot(q[1], q[2]) < 15 for q in win):
                return p[0]
    return None

groups = {"outward": [], "inward": [], "sideways": []}
for path in sys.argv[1:]:
    seen, t_end = load(path)
    vel = velocities(seen)
    cands = []
    for i, v in enumerate(vel):
        if v is None:
            continue
        sp = math.hypot(*v)
        r0 = math.hypot(seen[i][1], seen[i][2])
        if 100 <= sp <= 400 and 15 <= r0 <= 45:
            cands.append((sp, i))
    cands.sort(reverse=True)
    picked = []
    for sp, i in cands:
        if all(abs(seen[i][0] - seen[j][0]) > 1.5 for _, j in picked):
            picked.append((sp, i))
    for sp, i in picked:
        te, x0, y0 = seen[i]
        if t_end - te < 4.5:
            continue
        idx = [j for j, p in enumerate(seen) if te < p[0] <= te + 4.0]
        prev, gap = te, False
        for j in idx:
            if seen[j][0] - prev > 1.0:
                gap = True
                break
            prev = seen[j][0]
        if gap or not idx or (te + 4.0 - prev) > 1.0:
            continue
        r0 = math.hypot(x0, y0)
        vx, vy = vel[i]
        vr0 = (x0 * vx + y0 * vy) / r0
        cls = "outward" if vr0 > 50 else ("inward" if vr0 < -50 else "sideways")
        pts = [seen[j] for j in idx]
        turn = None
        if cls == "outward":
            for j in idx:
                if vel[j] is None:
                    continue
                r = math.hypot(seen[j][1], seen[j][2])
                if r > 3 and (seen[j][1] * vel[j][0] + seen[j][2] * vel[j][1]) / r <= 0:
                    turn = seen[j][0]
                    break
        t_c = first_centre(pts, turn if turn is not None else te)
        rmax = max(math.hypot(p[1], p[2]) for p in pts if turn is None or p[0] <= turn) if cls == "outward" else r0
        groups[cls].append(dict(sp=sp, r0=r0, turn=None if turn is None else turn - te,
                                extra=max(0.0, rmax - r0), total=None if t_c is None else t_c - te,
                                back=None if (t_c is None or turn is None) else t_c - turn))

def med(vals, fmt="{:.1f}"):
    vals = [v for v in vals if v is not None]
    return fmt.format(statistics.median(vals)) if vals else "-"

print("events that stayed on the plate (no loss of sight) after a push of 100-400 mm/s that started 15-45 mm from the centre")
print("class      events  reached<10mm  never(4s)  median: turn_s  extra_out_mm  back_s  total_s")
for k in ("outward", "inward", "sideways"):
    g = groups[k]
    if not g:
        continue
    reached = sum(1 for e in g if e["total"] is not None)
    print(f"{k:9}  {len(g):6d}  {reached:12d}  {len(g) - reached:9d}  "
          f"{med([e['turn'] for e in g]):>14}  {med([e['extra'] for e in g]):>12}  "
          f"{med([e['back'] for e in g]):>6}  {med([e['total'] for e in g]):>7}")
print("turn_s = time until the ball stops moving away from the centre; extra_out_mm = how much further out it goes meanwhile;")
print("back_s = from the turn-around until it is within 10 mm; total_s = from the push until within 10 mm.")
