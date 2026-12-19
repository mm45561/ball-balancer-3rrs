"""Run metrics that do NOT count the time spent bringing a fallen ball back.

Rule (agreed with owner, Dec 16): when the ball falls off or leaves the view, the time until we put it
back is not counted against the controller.
  fall      = ball not found for FALL_S or longer in a row (same as RECOVER_S in ball_balance_final.py).
              Shorter gaps are detection misses and still count against 'In view'.
  excluded  = from the first lost frame until the ball has been found again for REFOUND_FRAMES in a row,
              plus GRACE_S for the hand to let go.
  segments  = the run is cut at each excluded window. Settle and 'max after 3 s' are measured inside each
              segment from its own start, so a ball put back at the edge is judged on how it comes back.
Usage: python3 clean_metrics.py run.csv   (primary log only, not _diag.csv)
This is the "fall time excluded" view. For the review's strict view use compare_checked.py.
"""
import csv, math, sys

FALL_S = 0.5
REFOUND_FRAMES = 3
GRACE_S = 1.0
SETTLE_MM = 5.0


def load(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            if r["phase"] != "run":
                continue
            seen = r["found"] == "1" and r["right_mm"] != ""
            rows.append(dict(t=float(r["t_s"]), seen=seen,
                             x=float(r["right_mm"]) if seen else None,
                             y=float(r["front_mm"]) if seen else None,
                             roll=float(r["roll_deg"]), pitch=float(r["pitch_deg"]),
                             clamped=int(r["clamped"])))
    return rows


def windows(rows):
    """Return [(t_start, t_end)] of excluded time."""
    out, i, n = [], 0, len(rows)
    while i < n:
        if rows[i]["seen"]:
            i += 1
            continue
        j = i
        while j < n and not rows[j]["seen"]:
            j += 1
        gap_end_t = rows[j]["t"] if j < n else rows[-1]["t"]
        if gap_end_t - rows[i]["t"] >= FALL_S - 1e-9:      # a short miss at the very end is not a fall
            k = j
            while k < n and not all(rows[q]["seen"] for q in range(k, min(k + REFOUND_FRAMES, n))):
                k += 1
            end = (rows[k]["t"] if k < n else rows[-1]["t"]) + GRACE_S
            out.append((rows[i]["t"], end))
            while j < n and rows[j]["t"] < end:
                j += 1
        i = j
    merged = []
    for a, b in out:
        if merged and a <= merged[-1][1]:
            merged[-1] = (merged[-1][0], max(b, merged[-1][1]))
        else:
            merged.append((a, b))
    return merged


def seg_stats(seg):
    t0 = seg[0]["t"]
    pos = [r for r in seg if r["seen"]]
    settle = None
    for i, r in enumerate(pos):
        if all(math.hypot(q["x"], q["y"]) < SETTLE_MM for q in pos[i:]):
            settle = r["t"] - t0
            break
    late = [math.hypot(r["x"], r["y"]) for r in pos if r["t"] - t0 >= 3.0]
    return t0, seg[-1]["t"] - t0, settle, (max(late) if late else float("nan"))


def report(rows):
    if not rows:
        print("No run frames.")
        return
    wins = windows(rows)
    keep = [r for r in rows if not any(a <= r["t"] < b for a, b in wins)]
    segs, cur, prev = [], [], None
    for r in keep:
        if prev is not None and any(prev["t"] < a <= r["t"] for a, _ in wins):
            segs.append(cur)
            cur = []
        cur.append(r)
        prev = r
    if cur:
        segs.append(cur)
    total = rows[-1]["t"] - rows[0]["t"]
    excl = sum(min(b, rows[-1]["t"]) - a for a, b in wins)
    seen = [r for r in keep if r["seen"]]
    if not seen:
        print("No counted frame with a visible ball. Nothing to report.")
        return
    dist = [math.hypot(r["x"], r["y"]) for r in seen]
    print(f"Run {total:.1f} s. Falls: {len(wins)}. Time not counted: {excl:.1f} s. Counted: {total - excl:.1f} s.")
    for a, b in wins:
        print(f"  fall window {a:.1f} s -> {min(b, rows[-1]['t']):.1f} s")
    print(f"In view (counted time): {100.0 * len(seen) / len(keep):.0f}%   mean distance: "
          f"{sum(dist) / len(dist):.1f} mm   peak tilt: {max(math.hypot(r['roll'], r['pitch']) for r in keep):.1f} deg   "
          f"clamped: {sum(r['clamped'] for r in keep)}")
    for n, seg in enumerate(segs, 1):
        t0, dur, settle, late = seg_stats(seg)
        print(f"  segment {n}: from {t0:.1f} s, {dur:.1f} s long, settle "
              f"{'never' if settle is None else f'{settle:.2f} s'}, max distance after 3 s "
              f"{late:.1f} mm")


if __name__ == "__main__":
    report(load(sys.argv[1]))
