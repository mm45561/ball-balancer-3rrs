#!/usr/bin/env python3
"""Track the ball with the camera. Prints position in pixels and mm, frame rate and delay.

    python3 ball_detect.py --seconds 10
    python3 ball_detect.py --seconds 10 --preview preview.jpg     also saves the last frame, annotated

The camera only. This script never touches the servos.
"""
import argparse
import time

import cv2
import yaml

from camera import Camera
from detector import Detector


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--seconds", type=float, default=10)
    parser.add_argument("--preview", help="save an annotated JPEG here at the end")
    parser.add_argument("--config", default="config.yaml")
    args = parser.parse_args()

    with open(args.config) as f:
        config = yaml.safe_load(f)
    detector = Detector(config["detector"])

    frames = found = dropped = 0
    delays_ms = []
    process_ms = []
    sequence = 0
    frame = detection = None
    with Camera(config["camera"]) as camera:
        time.sleep(1)  # let the white balance settle
        print("Tracking. Ctrl+C to stop.", flush=True)
        started = last_print = time.monotonic()
        try:
            while time.monotonic() - started < args.seconds:
                frame, timestamp_ns, new_sequence = camera.read(sequence)
                dropped += new_sequence - sequence - 1 if sequence else 0
                sequence = new_sequence
                begin = time.monotonic()
                detection = detector.detect(frame)
                done = time.monotonic()
                process_ms.append((done - begin) * 1000)
                delays_ms.append((time.monotonic_ns() - timestamp_ns) / 1e6)
                frames += 1
                found += detection is not None
                if done - last_print >= 0.5:
                    last_print = done
                    if detection is None:
                        print("ball not found", flush=True)
                    else:
                        edge = "  (touches frame edge, position less reliable)" if detection.touches_frame_edge else ""
                        print(f"x={detection.x_px:6.1f} y={detection.y_px:6.1f} px   "
                              f"right={detection.plate_x_mm:+6.1f} front={detection.plate_y_mm:+6.1f} mm   "
                              f"r={detection.radius_px:5.1f} px  "
                              f"round={detection.circularity:.2f}{edge}", flush=True)
        except KeyboardInterrupt:
            print()
        elapsed = time.monotonic() - started

    delays_ms.sort()
    process_ms.sort()
    print(f"Frames: {frames} in {elapsed:.1f} s = {frames / elapsed:.1f} fps. "
          f"Skipped by the detector: {dropped}. Ball found in {found} ({100 * found / max(frames, 1):.0f}%).")
    if delays_ms:
        print(f"Delay, frame start to result: median {delays_ms[len(delays_ms) // 2]:.1f} ms, "
              f"worst {delays_ms[-1]:.1f} ms. Detector alone: median "
              f"{process_ms[len(process_ms) // 2]:.1f} ms, worst {process_ms[-1]:.1f} ms.")
    if args.preview and frame is not None:
        cv2.imwrite(args.preview, detector.annotate(frame, detection))
        print(f"Saved {args.preview}")


if __name__ == "__main__":
    main()
