"""Picamera2 capture in a background thread, keeping only the newest frame."""
import threading
import time

from picamera2 import Picamera2


class Camera:
    """Frames are BGR arrays: picamera2's "RGB888" is B, G, R in memory, as OpenCV expects."""

    def __init__(self, config):
        self.config = config
        self.picam2 = Picamera2()
        size = (config["width"], config["height"])
        frame_us = round(1e6 / config["fps"])
        self.picam2.configure(self.picam2.create_video_configuration(
            main={"size": size, "format": "RGB888"},
            raw={"size": tuple(config["sensor_size"])},
            buffer_count=4,
            controls={
                "FrameDurationLimits": (frame_us, frame_us),
                "AfMode": 0,  # manual
                "LensPosition": config["lens_position"],
                "AeEnable": False,
                "ExposureTime": config["exposure_us"],
                "AnalogueGain": config["analogue_gain"],
            },
        ))
        self.condition = threading.Condition()
        self.frame = None
        self.timestamp_ns = 0
        self.sequence = 0
        self.running = False
        self.error = None
        self.thread = threading.Thread(target=self._capture_loop, daemon=True)

    def start(self):
        self.picam2.start()
        self.running = True
        self.thread.start()

    def _capture_loop(self):
        try:
            while self.running:
                request = self.picam2.capture_request()
                try:
                    frame = request.make_array("main")
                    timestamp_ns = request.get_metadata()["SensorTimestamp"]
                finally:
                    request.release()
                with self.condition:
                    self.frame = frame
                    self.timestamp_ns = timestamp_ns
                    self.sequence += 1
                    self.condition.notify_all()
        except Exception as exc:
            with self.condition:
                self.error = exc
                self.condition.notify_all()

    def read(self, last_sequence=0, timeout_s=1.0):
        """Wait for a frame newer than last_sequence. Returns (frame, timestamp_ns, sequence)."""
        deadline = time.monotonic() + timeout_s
        with self.condition:
            while self.sequence <= last_sequence and self.error is None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(f"no new camera frame in {timeout_s} s")
                self.condition.wait(remaining)
            if self.error is not None:
                raise RuntimeError(f"camera thread failed: {self.error}")
            return self.frame, self.timestamp_ns, self.sequence

    def stop(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=2)
        self.picam2.stop()
        self.picam2.close()

    def __enter__(self):
        self.start()
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.stop()
