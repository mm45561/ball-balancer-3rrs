import csv, sys, math, collections
bins = collections.defaultdict(list)
with open(sys.argv[1]) as f:
    for r in csv.DictReader(f):
        if r["phase"] != "run":
            continue
        found = r["found"] == "1"
        d = math.hypot(float(r["right_mm"]), float(r["front_mm"])) if found else None
        tilt = math.hypot(float(r["roll_deg"]), float(r["pitch_deg"]))
        bins[int(float(r["t_s"]) // 4)].append((found, d, tilt))
print("  t_s   seen%  mean_mm  min_mm  max_mm  tilt_deg")
for b in sorted(bins):
    rows = bins[b]
    ds = [x[1] for x in rows if x[0]]
    seen = 100.0 * len(ds) / len(rows)
    tilt = sum(x[2] for x in rows) / len(rows)
    if ds:
        print(f"{b*4:5d}  {seen:5.0f}  {sum(ds)/len(ds):7.1f}  {min(ds):6.1f}  {max(ds):6.1f}  {tilt:8.1f}")
    else:
        print(f"{b*4:5d}  {seen:5.0f}      -       -       -  {tilt:8.1f}")
