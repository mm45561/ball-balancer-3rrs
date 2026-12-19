import csv, sys, math, statistics

def load(path):
    rows, n_all = [], 0
    with open(path) as f:
        for r in csv.DictReader(f):
            if r.get("phase", "run") != "run":
                continue
            n_all += 1
            if r["found"] == "1":
                rows.append((float(r["t_s"]), float(r["right_mm"]), float(r["front_mm"])))
    return rows, n_all

def settle(rows, inner, outer):
    for p in rows:
        if math.hypot(p[1], p[2]) < inner:
            win = [q for q in rows if p[0] <= q[0] <= p[0] + 0.5]
            if win[-1][0] - p[0] >= 0.45 and all(math.hypot(q[1], q[2]) < outer for q in win):
                return p[0]
    return None

def fmt(v):
    return "never" if v is None else f"{v:.1f}"

print("test  start_x  start_y  start_mm  s_to_10mm  s_to_5mm  max_mm_after_1s  seen%")
t10s, t5s = [], []
for k, path in enumerate(sorted(sys.argv[1:]), 1):
    rows, n_all = load(path)
    if not rows:
        print(f"{k:4d}  ball never seen in {path}")
        continue
    x0, y0 = rows[0][1], rows[0][2]
    t10, t5 = settle(rows, 10, 15), settle(rows, 5, 8)
    worst = max([math.hypot(p[1], p[2]) for p in rows if p[0] > 1.0] or [0.0])
    print(f"{k:4d}  {x0:+7.1f}  {y0:+7.1f}  {math.hypot(x0, y0):8.1f}  {fmt(t10):>9}  {fmt(t5):>8}  {worst:15.1f}  {100 * len(rows) / max(n_all, 1):5.0f}")
    t10s.append(t10)
    t5s.append(t5)
ok10 = [v for v in t10s if v is not None]
ok5 = [v for v in t5s if v is not None]
print(f"within 10 mm: {len(ok10)} of {len(t10s)} tests" + (f", median {statistics.median(ok10):.1f} s, slowest {max(ok10):.1f} s" if ok10 else ""))
print(f"within 5 mm:  {len(ok5)} of {len(t5s)} tests" + (f", median {statistics.median(ok5):.1f} s, slowest {max(ok5):.1f} s" if ok5 else ""))
