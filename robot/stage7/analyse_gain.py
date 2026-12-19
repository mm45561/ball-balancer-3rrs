#!/usr/bin/env python3
"""Fit ball acceleration against commanded tilt from tilt_ramp.py logs (open loop, no feedback).

    python3 analyse_gain.py stage7/gain_030.csv:30 stage7/gain_210.csv:210 ...

Model per frame window: a = G * (k * R(phi) * tilt_vector + slope), G = 5/7 g per degree (solid ball).
k > 0 means the ball rolls the way config.yaml's directions predict; phi is the axis rotation error.
"""
import csv
import math
import sys

import numpy as np

G = 9810 * 5 / 7 * math.pi / 180   # mm/s^2 per degree, solid ball
WIN = 4                            # half window, frames


def load(path):
    rows = list(csv.DictReader(open(path)))
    t = np.array([float(r["time_s"]) for r in rows])
    found = np.array([r["found"] == "1" for r in rows])
    x = np.array([float(r["right_mm"]) if r["right_mm"] else np.nan for r in rows])
    y = np.array([float(r["front_mm"]) if r["front_mm"] else np.nan for r in rows])
    tilt = np.array([float(r["tilt_deg"]) for r in rows])
    return t, found, x, y, tilt


def run_summary(path, heading):
    t, found, x, y, tilt = load(path)
    ramp = next((i for i in range(len(t)) if tilt[i] > 0), len(t))
    still = [i for i in range(ramp) if found[i]]
    if not still:
        return None, []
    x0, y0 = np.median(x[still]), np.median(y[still])
    spread = max(np.nanstd(x[still]), np.nanstd(y[still]))
    moved = [i for i in range(len(t)) if found[i] and math.hypot(x[i] - x0, y[i] - y0) > 2.0]
    break_tilt = tilt[moved[0]] if moved else None
    pre_moving = bool(moved) and moved[0] < ramp
    seen = [i for i in range(ramp, len(t)) if found[i] and tilt[i] > 0]
    gap = next((j for j in range(1, len(seen)) if seen[j] - seen[j - 1] > 5), len(seen))
    last = seen[gap - 1] if seen else ramp - 1
    went = math.degrees(math.atan2(y[last] - y0, x[last] - x0)) % 360
    dist = math.hypot(x[last] - x0, y[last] - y0)
    windows = []
    u = (math.cos(math.radians(heading)), math.sin(math.radians(heading)))
    for i in range(WIN, len(t) - WIN):
        w = slice(i - WIN, i + WIN + 1)
        if not found[w].all() or tilt[i] < 0.1 or (moved and i < moved[0]):
            continue
        tt = t[w] - t[i]
        cx, cy = np.polyfit(tt, x[w], 2), np.polyfit(tt, y[w], 2)
        resid = max(np.abs(np.polyval(cx, tt) - x[w]).max(), np.abs(np.polyval(cy, tt) - y[w]).max())
        if resid > 1.0:
            continue
        windows.append((2 * cx[0], 2 * cy[0], tilt[i] * u[0], tilt[i] * u[1]))
    info = dict(path=path, heading=heading, start=(round(x0, 1), round(y0, 1)), still_spread=round(spread, 2),
                break_tilt=None if break_tilt is None else round(float(break_tilt), 2),
                moving_before_tilt=pre_moving, went=round(went), dist=round(dist, 1), windows=len(windows))
    return info, windows


def main():
    all_w = []
    for arg in sys.argv[1:]:
        path, heading = arg.rsplit(":", 1)
        info, windows = run_summary(path, float(heading))
        print(info)
        if info and not info["moving_before_tilt"]:
            all_w += windows
    if len(all_w) < 10:
        print("too few clean windows:", len(all_w))
        return
    a = np.array(all_w)
    # a = G*(M @ c + s), M = [[p, -q], [q, p]] (scaled rotation), p = k cos phi, q = k sin phi
    rows, rhs = [], []
    for ax, ay, cx, cy in a:
        rows.append([cx, -cy, 1, 0]); rhs.append(ax / G)
        rows.append([cy, cx, 0, 1]); rhs.append(ay / G)
    sol, *_ = np.linalg.lstsq(np.array(rows), np.array(rhs), rcond=None)
    p, q, sx, sy = sol
    pred = np.array(rows) @ sol
    rms = math.sqrt(np.mean((pred - np.array(rhs)) ** 2)) * G
    print(f"windows {len(a)}: k = {math.hypot(p, q) * math.copysign(1, p):+.2f} (real deg per commanded deg), "
          f"axis error {math.degrees(math.atan2(q, p)):+.0f} deg, slope {math.hypot(sx, sy):.2f} deg towards "
          f"{math.degrees(math.atan2(sy, sx)) % 360:.0f}, fit rms {rms:.0f} mm/s^2")


if __name__ == "__main__":
    main()
