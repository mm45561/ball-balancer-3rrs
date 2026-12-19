"""Run ball_balance_final.py exactly as usual and ALSO serve the live camera view while it runs.

Open http://192.168.1.103:8080 in the laptop browser (left = raw frame, right = detector mask and verdict).
ball_balance_final.py and detector.py are not changed: every frame the controller passes to Detector.detect
is also handed to a background thread that draws the view at about 10 fps.
"""
import sys
import threading
import time
from http.server import ThreadingHTTPServer

import cv2
import yaml

import ball_balance_final as bbf
import detector as detector_module
import live_view as lv

latest = {"frame": None, "n": 0}
latest_cond = threading.Condition()
original_detect = detector_module.Detector.detect


def detect_and_share(self, frame):
    with latest_cond:
        latest["frame"] = frame
        latest["n"] += 1
        latest_cond.notify()
    return original_detect(self, frame)


class ViewDetector(detector_module.Detector):
    detect = original_detect  # the viewer's own detector must not feed itself


def view_loop(cfg):
    view_detector = ViewDetector(cfg)
    last = 0
    last_send = 0.0
    while True:
        with latest_cond:
            while latest["n"] == last:
                latest_cond.wait(1.0)
            frame, last = latest["frame"], latest["n"]
        now = time.monotonic()
        if now - last_send < 0.1:
            continue
        last_send = now
        view, _, _ = lv.build_view(frame, view_detector, cfg)
        ok, jpg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with lv.cond:
                lv.state["jpeg"] = jpg.tobytes()
                lv.state["n"] += 1
                lv.cond.notify_all()


def main():
    cfg = yaml.safe_load(open("config.yaml"))["detector"]
    try:
        server = ThreadingHTTPServer(("0.0.0.0", lv.PORT), lv.Handler)
    except OSError as exc:
        sys.exit(f"Port {lv.PORT} is busy ({exc}). Stop live_view.py first (Ctrl+C), then run again.")
    detector_module.Detector.detect = detect_and_share
    threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=view_loop, args=(cfg,), daemon=True).start()
    print(f"Camera view while running: http://192.168.1.103:{lv.PORT}", flush=True)
    bbf.main()


if __name__ == "__main__":
    main()
