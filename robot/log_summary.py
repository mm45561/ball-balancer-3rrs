#!/usr/bin/env python3
"""Print a per-second summary of a balance.py CSV log.

    python3 log_summary.py stage5/sign3.csv
"""
import csv
import statistics
import sys


def median(rows, key):
    return statistics.median(float(row[key]) for row in rows)


def main():
    with open(sys.argv[1]) as f:
        rows = list(csv.DictReader(f))
    print(f"rows {len(rows)}, found {sum(int(r['found']) for r in rows)}, "
          f"clamped {sum(int(r['clamped']) for r in rows)}")
    for second in range(int(float(rows[-1]["time_s"])) + 1):
        window = [r for r in rows if second <= float(r["time_s"]) < second + 1]
        seen = [r for r in window if r["found"] == "1"]
        if not window:
            continue
        where = (f"right={median(seen, 'right_mm'):+6.1f} front={median(seen, 'front_mm'):+6.1f} mm"
                 if seen else "no ball")
        pulses = {channel: median(window, f"pulse_{channel}") for channel in (4, 5, 6)}
        spread = max(pulses.values()) - min(pulses.values())
        highest = f"ch{max(pulses, key=pulses.get)}" if spread >= 4 else "level"
        print(f"{second:2d}-{second + 1:2d}s found {len(seen):3d}/{len(window):3d} {where}  "
              f"roll={median(window, 'roll_deg'):+.2f} pitch={median(window, 'pitch_deg'):+.2f}  "
              f"ch4/5/6={pulses[4]:.0f}/{pulses[5]:.0f}/{pulses[6]:.0f}  highest={highest}")


if __name__ == "__main__":
    main()
