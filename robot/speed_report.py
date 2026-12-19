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

BINS = [(60, 100), (100, 150), (150, 200), (200, 300), (300, 10000)]
stats = {b: dict(n=0, stayed=0, lost=0, unclear=0, ttc=[]) for b in BINS}
lost_list = []
for path in sys.argv[1:]:
    seen, t_end = load(path)
    vel = velocities(seen)
    cands = [(math.hypot(*v), i) for i, v in enumerate(vel) if v is not None and 60 <= math.hypot(*v) < 1500]
    cands.sort(reverse=True)
    events = []
    for sp, i in cands:
        if all(abs(seen[i][0] - seen[j][0]) > 1.0 for _, j in events):
            events.append((sp, i))
    for sp, i in events:
        te = seen[i][0]
        if t_end - te < 4.5:
            continue
        after = [p for p in seen if te < p[0] <= te + 4.0]
        prev, gap_at, last = te, None, seen[i]
        for p in after + [(te + 4.0, None, None)]:
            if p[0] - prev > 1.0:
                gap_at = prev
                break
            if p[1] is not None:
                last = p
            prev = p[0]
        b = next(bb for bb in BINS if bb[0] <= sp < bb[1])
        stats[b]["n"] += 1
        if gap_at is not None:
            if math.hypot(last[1], last[2]) > 30:
                stats[b]["lost"] += 1
                lost_list.append((sp, math.hypot(seen[i][1], seen[i][2]), path, te))
            else:
                stats[b]["unclear"] += 1
        else:
            stats[b]["stayed"] += 1
            for p in after:
                if math.hypot(p[1], p[2]) < 10:
                    window = [q for q in after if p[0] <= q[0] <= p[0] + 0.5]
                    if all(math.hypot(q[1], q[2]) < 15 for q in window):
                        stats[b]["ttc"].append(p[0] - te)
                        break
print("speed mm/s   events  stayed_on_plate  lost_at_edge  unclear  median_s_to_centre(<10mm)  slowest_s")
for b in BINS:
    s = stats[b]
    if s["n"] == 0:
        continue
    lab = f"{b[0]}-{b[1]}" if b[1] < 10000 else f"{b[0]}+"
    med = f"{statistics.median(s['ttc']):.1f}" if s["ttc"] else "-"
    mx = f"{max(s['ttc']):.1f}" if s["ttc"] else "-"
    print(f"{lab:>10}  {s['n']:7d}  {s['stayed']:15d}  {s['lost']:12d}  {s['unclear']:7d}  {med:>24}  {mx:>9}")
print("--- fastest 'lost at the edge' cases (speed mm/s, distance from centre at the speed peak, file, time):")
for sp, r, path, te in sorted(lost_list, reverse=True)[:6]:
    print(f"{sp:6.0f}  {r:5.1f} mm  {path.split('/')[-1]}  at {te:.1f} s")
