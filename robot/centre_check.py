#!/usr/bin/env python3
"""Compare the ball's position with plate_center_px. Uses the camera only, never the servo bus.

    python3 centre_check.py                 ball on the true centre, hands out of view
"""
import argparse
import statistics
import time

import yaml

from camera import Camera
from detector import Detector

SECONDS = 2.0


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()
    with open(args.config) as f:
        settings = yaml.safe_load(f)["detector"]
    camera_settings = yaml.safe_load(open(args.config))["camera"]
    detector = Detector(settings)
    seen = []
    frames = 0
    began = time.monotonic()
    with Camera(camera_settings) as camera:
        print(f"Camera ready {time.monotonic() - began:.2f} s after opening", flush=True)
        time.sleep(0.5)
        sequence = 0
        started = time.monotonic()
        while time.monotonic() - started < SECONDS:
            frame, _, sequence = camera.read(sequence)
            frames += 1
            found = detector.detect(frame)
            if found is not None:
                seen.append(found)
    print(f"Ball seen in {len(seen)} of {frames} frames")
    if not seen:
        return 1
    right = statistics.median(d.plate_x_mm for d in seen)
    front = statistics.median(d.plate_y_mm for d in seen)
    print(f"Radius {statistics.median(d.radius_px for d in seen):.1f} px, plate_center_px {settings['plate_center_px']}")
    print(f"Ball reads right {right:+.2f}, front {front:+.2f} mm, {(right ** 2 + front ** 2) ** 0.5:.2f} mm from plate_center_px")
    print(f"Spread right {max(d.plate_x_mm for d in seen) - min(d.plate_x_mm for d in seen):.2f}, "
          f"front {max(d.plate_y_mm for d in seen) - min(d.plate_y_mm for d in seen):.2f} mm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
