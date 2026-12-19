#!/usr/bin/env python3
"""Camera only, never touches the servo bus. Records where the ball is in the image for one ruler point.

    python3 stage7/calib_point.py centre
    python3 stage7/calib_point.py ch4 --mm 30

Saves the median pixel position over about 2 s into stage7/calib_points.json under the label, with the
ruler position in plate mm: centre is (0, 0); chN is --mm from the centre towards that arm, using the arm
directions in config.yaml (x right, y front).
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import yaml

sys.path.insert(0, ".")
from camera import Camera       # noqa: E402
from detector import Detector   # noqa: E402

POINTS = "stage7/calib_points.json"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("label", help="centre, ch4, ch5 or ch6")
    parser.add_argument("--mm", type=float, default=30.0)
    parser.add_argument("--seconds", type=float, default=2.0)
    args = parser.parse_args()
    settings = yaml.safe_load(open("config.yaml"))
    if args.label == "centre":
        plate = (0.0, 0.0)
    else:
        arm = settings["kinematics"]["arms"][int(args.label[2:])]
        norm = math.hypot(arm["x"], arm["y"])
        plate = (args.mm * arm["x"] / norm, args.mm * arm["y"] / norm)
    detector = Detector(settings["detector"])
    camera = Camera(settings["camera"])
    camera.start()
    time.sleep(1)
    found, frames, seq = [], 0, 0
    try:
        start = time.monotonic()
        while time.monotonic() - start < args.seconds:
            frame, _, seq = camera.read(seq)
            frames += 1
            d = detector.detect(frame)
            if d is not None:
                found.append((d.x_px, d.y_px, d.radius_px))
    finally:
        camera.stop()
    if len(found) < frames * 0.8:
        sys.exit(f"Ball seen in only {len(found)} of {frames} frames. Nothing saved.")
    a = np.array(found)
    px = [float(v) for v in np.median(a, axis=0)]
    spread = float(max(np.ptp(a[:, 0]), np.ptp(a[:, 1])))
    points = json.load(open(POINTS)) if os.path.exists(POINTS) else {}
    points[args.label] = {"px": px[:2], "radius_px": px[2], "plate_mm": plate, "spread_px": spread,
                          "frames": frames, "found": len(found), "time": time.strftime("%H:%M:%S")}
    json.dump(points, open(POINTS, "w"), indent=2)
    print(f"{args.label}: image ({px[0]:.1f}, {px[1]:.1f}) px, radius {px[2]:.1f} px, spread {spread:.1f} px, "
          f"seen {len(found)}/{frames}. Ruler position {plate[0]:+.1f}, {plate[1]:+.1f} mm. Saved.")


if __name__ == "__main__":
    main()
