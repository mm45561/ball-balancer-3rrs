#!/usr/bin/env python3
"""Measure the ball's colour and suggest an HSV range. Hold the ball on the plate first.

    python3 hsv_calibrate.py
    python3 hsv_calibrate.py --save calibrate.jpg     also saves the frame with the selected pixels

Uses the strongest colour inside the plate circle, excluding fingers by hue. The camera only.
"""
import argparse
import time

import cv2
import numpy as np
import yaml

from camera import Camera


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--save")
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    with open(args.config) as f:
        config = yaml.safe_load(f)
    settings = config["detector"]

    with Camera(config["camera"]) as camera:
        time.sleep(1)
        frame, _, _ = camera.read()

    plate = np.zeros(frame.shape[:2], dtype=np.uint8)
    cv2.circle(plate, (round(settings["plate_center_px"][0]), round(settings["plate_center_px"][1])),
               round(settings["plate_radius_px"]), 255, -1)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    # Pink to magenta only. Skin sits near H 0-15, so it isn't included.
    candidates = cv2.bitwise_and(cv2.inRange(hsv, (135, 70, 40), (179, 255, 255)), plate)
    pixels = hsv[candidates > 0]
    print(f"Frame mean B,G,R: {frame.mean(axis=(0, 1)).round(1).tolist()}")
    print(f"Pink pixels found: {len(pixels)}")
    if len(pixels) < 50:
        print("Not enough pink. Is the ball in view and lit from the side?")
        return
    low = np.percentile(pixels, 2, axis=0)
    median = np.percentile(pixels, 50, axis=0)
    high = np.percentile(pixels, 98, axis=0)
    print(f"Hue {low[0]:.0f} / {median[0]:.0f} / {high[0]:.0f}   Sat {low[1]:.0f} / {median[1]:.0f} / {high[1]:.0f}"
          f"   Val {low[2]:.0f} / {median[2]:.0f} / {high[2]:.0f}   (2% / median / 98%)")
    print(f"Suggested hsv_lower: [{max(low[0] - 5, 0):.0f}, {max(low[1] - 25, 0):.0f}, {max(low[2] - 25, 0):.0f}]")
    print(f"Suggested hsv_upper: [{min(high[0] + 5, 179):.0f}, 255, 255]")
    if args.save:
        image = frame.copy()
        image[candidates > 0] = (0, 255, 0)
        cv2.imwrite(args.save, image)
        print(f"Saved {args.save}")


if __name__ == "__main__":
    main()
