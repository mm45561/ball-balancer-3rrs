"""Live camera view over HTTP: left = raw frame, right = what the detector sees (dark mask + verdict per blob)."""
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import yaml

PORT = 8080
state = {"jpeg": None, "n": 0}
cond = threading.Condition()
PAGE = (b"<!doctype html><html><head><meta charset=utf-8><title>camera</title>"
        b"<style>body{margin:0;background:#111}img{width:100%;display:block}</style></head>"
        b"<body><img src='/stream.mjpg'></body></html>")


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if not self.path.startswith("/stream.mjpg"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(PAGE)))
            self.end_headers()
            self.wfile.write(PAGE)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        last = 0
        try:
            while True:
                with cond:
                    while state["n"] == last:
                        cond.wait(2)
                    jpg, last = state["jpeg"], state["n"]
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                self.wfile.write(jpg)
                self.wfile.write(b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass


def verdict(area, circ, radius, cfg):
    if area < cfg["min_area_px"]:
        return f"too small (<{cfg['min_area_px']})"
    if circ < cfg["min_circularity"]:
        return f"not round (<{cfg['min_circularity']})"
    if radius > cfg["max_radius_px"]:
        return f"too big (r>{cfg['max_radius_px']})"
    return "OK"


def build_view(frame, det, cfg):
    mask = det._mask(frame)
    result = det.detect(frame)
    right = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
    center = (round(det.center_x), round(det.center_y))
    cv2.circle(right, center, round(det.plate_radius_px), (255, 255, 0), 1)
    cv2.drawMarker(right, center, (255, 255, 0), cv2.MARKER_CROSS, 16, 1)
    contours = sorted(cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0],
                      key=cv2.contourArea, reverse=True)[:3]
    lines = []
    for i, contour in enumerate(contours):
        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, True)
        circ = 4 * np.pi * area / perimeter ** 2 if perimeter else 0.0
        (cx, cy), radius = cv2.minEnclosingCircle(contour)
        text = verdict(area, circ, radius, cfg)
        lines.append(f"blob{i + 1}: area={area:.0f} r={radius:.0f} circ={circ:.2f} at ({cx:.0f},{cy:.0f}) {text}")
        cv2.drawContours(right, [contour], -1, (0, 255, 0) if text == "OK" else (0, 200, 255), 2)
    if result is None:
        head = "NO BALL"
        colour = (0, 0, 255)
    else:
        head = f"BALL right={result.plate_x_mm:+.1f} front={result.plate_y_mm:+.1f} mm r={result.radius_px:.0f}px"
        colour = (0, 255, 0)
        cv2.circle(right, (round(result.x_px), round(result.y_px)), round(result.radius_px), (0, 255, 0), 2)
    cv2.putText(right, head, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, colour, 2)
    for i, text in enumerate(lines):
        cv2.putText(right, text, (8, 44 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    left = frame.copy()
    cv2.putText(left, "RAW camera frame", (8, left.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    return np.hstack([left, right]), head, lines


def main():
    from camera import Camera
    from detector import Detector
    settings = yaml.safe_load(open("config.yaml"))
    cfg = settings["detector"]
    det = Detector(cfg)
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"Open in the laptop browser: http://192.168.1.103:{PORT}   (Ctrl+C here to stop)", flush=True)
    with Camera(settings["camera"]) as cam:
        seq = 0
        last_send = 0.0
        last_print = 0.0
        try:
            while True:
                frame, _, seq = cam.read(seq)
                now = time.monotonic()
                if now - last_send < 0.05:
                    continue
                last_send = now
                view, head, lines = build_view(frame, det, cfg)
                ok, jpg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 80])
                if ok:
                    with cond:
                        state["jpeg"] = jpg.tobytes()
                        state["n"] += 1
                        cond.notify_all()
                if now - last_print > 2.0:
                    last_print = now
                    print(head, "|", lines[0] if lines else "no dark blob at all", flush=True)
        except KeyboardInterrupt:
            print("stopped")


if __name__ == "__main__":
    main()
