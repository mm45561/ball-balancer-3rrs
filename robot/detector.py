"""Find the ball by colour inside the plate circle, and convert pixels to mm from its centre."""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Detection:
    x_px: float
    y_px: float
    radius_px: float
    x_mm: float
    y_mm: float
    plate_x_mm: float
    plate_y_mm: float
    area_px: float
    circularity: float
    touches_frame_edge: bool


class Detector:
    """x_mm is positive to the right of the image and y_mm towards the top of the image.

    plate_x_mm is positive towards the plate's right, and plate_y_mm towards its front.
    plate_x_angle_deg is the direction of plate +x in the image, anticlockwise from image right.
    """

    def __init__(self, config):
        self.lower = np.array(config["hsv_lower"], dtype=np.uint8)
        self.upper = np.array(config["hsv_upper"], dtype=np.uint8)
        self.center_x = config["plate_center_px"][0]
        self.center_y = config["plate_center_px"][1]
        self.plate_radius_px = config["plate_radius_px"]
        self.px_per_mm = config["px_per_mm"]
        self.min_area_px = config["min_area_px"]
        self.min_circularity = config["min_circularity"]
        self.max_radius_px = config["max_radius_px"]
        angle = np.radians(config["plate_x_angle_deg"])
        self.cos_angle = float(np.cos(angle))
        self.sin_angle = float(np.sin(angle))
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        self.thin_kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (21, 21))
        self.plate_mask = None

    def _mask(self, frame):
        if self.plate_mask is None or self.plate_mask.shape != frame.shape[:2]:
            self.plate_mask = np.zeros(frame.shape[:2], dtype=np.uint8)
            cv2.circle(self.plate_mask, (round(self.center_x), round(self.center_y)),
                       round(self.plate_radius_px), 255, -1)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower, self.upper)
        mask = cv2.bitwise_and(mask, self.plate_mask)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        return cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.thin_kernel)

    def detect(self, frame):
        """Return a Detection, or None if no ball is found."""
        contours, _ = cv2.findContours(self._mask(frame), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for contour in sorted(contours, key=cv2.contourArea, reverse=True):
            area = cv2.contourArea(contour)
            if area < self.min_area_px:
                break
            perimeter = cv2.arcLength(contour, True)
            if perimeter == 0:
                continue
            circularity = 4 * np.pi * area / perimeter ** 2
            if (circularity >= self.min_circularity
                    and cv2.minEnclosingCircle(contour)[1] <= self.max_radius_px):
                best = contour, area, circularity
                break
        if best is None:
            return None

        contour, area, circularity = best
        (x_px, y_px), radius_px = cv2.minEnclosingCircle(contour)
        box_x, box_y, box_w, box_h = cv2.boundingRect(contour)
        height, width = frame.shape[:2]
        touches_edge = (box_x <= 0 or box_y <= 0 or box_x + box_w >= width or box_y + box_h >= height)
        x_mm = (x_px - self.center_x) / self.px_per_mm
        y_mm = (self.center_y - y_px) / self.px_per_mm
        return Detection(
            x_px, y_px, radius_px, x_mm, y_mm,
            x_mm * self.cos_angle + y_mm * self.sin_angle,
            -x_mm * self.sin_angle + y_mm * self.cos_angle,
            area, circularity, touches_edge)

    def annotate(self, frame, detection):
        """Return a copy of the frame with the plate circle and any detection drawn on it."""
        image = frame.copy()
        center = (round(self.center_x), round(self.center_y))
        cv2.circle(image, center, round(self.plate_radius_px), (255, 255, 0), 1)
        cv2.drawMarker(image, center, (255, 255, 0), cv2.MARKER_CROSS, 16, 1)
        if detection is None:
            cv2.putText(image, "NO BALL", (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            return image
        ball = (round(detection.x_px), round(detection.y_px))
        cv2.circle(image, ball, round(detection.radius_px), (0, 255, 0), 2)
        cv2.drawMarker(image, ball, (0, 255, 0), cv2.MARKER_CROSS, 16, 2)
        cv2.putText(image, f"right={detection.plate_x_mm:+.1f} front={detection.plate_y_mm:+.1f} mm", (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        return image
