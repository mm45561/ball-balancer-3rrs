"""Detector tests on drawn images and the saved photo. Run: python3 -m unittest -v"""
import os
import unittest

import cv2
import numpy as np

from detector import Detector

CONFIG = {
    "hsv_lower": [160, 150, 50],
    "hsv_upper": [178, 255, 255],
    "max_radius_px": 70,
    "plate_x_angle_deg": 48,
    "plate_center_px": [341.5, 245],
    "plate_radius_px": 219.5,
    "px_per_mm": 4.585,
    "min_area_px": 300,
    "min_circularity": 0.6,
}
PINK_BGR = (140, 40, 220)
SKIN_BGR = (120, 150, 200)
PHOTO = "stage4/wide_now.jpg"


def blank():
    return np.full((360, 640, 3), 200, dtype=np.uint8)


class DetectorTest(unittest.TestCase):
    def setUp(self):
        self.detector = Detector(CONFIG)

    def test_no_ball_returns_none(self):
        self.assertIsNone(self.detector.detect(blank()))

    def test_ball_position_in_pixels_and_mm(self):
        frame = blank()
        cv2.circle(frame, (400, 200), 57, PINK_BGR, -1)
        found = self.detector.detect(frame)
        self.assertAlmostEqual(found.x_px, 400, delta=1.5)
        self.assertAlmostEqual(found.y_px, 200, delta=1.5)
        self.assertAlmostEqual(found.x_mm, (400 - 341.5) / 4.585, delta=0.4)
        self.assertAlmostEqual(found.y_mm, (245 - 200) / 4.585, delta=0.4)
        self.assertFalse(found.touches_frame_edge)

    def test_plate_axes_are_rotated_from_the_image(self):
        for angle_deg, right, front in ((48, 1, 0), (138, 0, 1), (228, -1, 0), (318, 0, -1)):
            angle = np.radians(angle_deg)
            frame = blank()
            x_px = 341.5 + 100 * np.cos(angle)
            y_px = 245 - 100 * np.sin(angle)
            cv2.circle(frame, (round(x_px), round(y_px)), 50, PINK_BGR, -1)
            found = self.detector.detect(frame)
            self.assertAlmostEqual(found.plate_x_mm, right * 100 / 4.585, delta=1)
            self.assertAlmostEqual(found.plate_y_mm, front * 100 / 4.585, delta=1)

    def test_image_up_is_positive_y(self):
        frame = blank()
        cv2.circle(frame, (341, 120), 40, PINK_BGR, -1)
        self.assertGreater(self.detector.detect(frame).y_mm, 0)

    def test_skin_is_ignored(self):
        frame = blank()
        cv2.circle(frame, (400, 200), 57, SKIN_BGR, -1)
        self.assertIsNone(self.detector.detect(frame))

    def test_low_saturation_reddish_skin_touching_the_ball_is_not_merged(self):
        frame = blank()
        cv2.circle(frame, (400, 200), 57, PINK_BGR, -1)
        cv2.rectangle(frame, (440, 180), (540, 240), (70, 60, 95), -1)
        found = self.detector.detect(frame)
        self.assertAlmostEqual(found.x_px, 400, delta=4)
        self.assertLess(found.radius_px, 62)

    def test_oversized_pink_blob_is_rejected(self):
        frame = blank()
        cv2.circle(frame, (340, 240), 90, PINK_BGR, -1)
        self.assertIsNone(self.detector.detect(frame))

    @unittest.skipUnless(os.path.exists("stage4/track.jpg"), "saved frame not on this machine")
    def test_saved_frame_with_hand_finds_ball(self):
        found = self.detector.detect(cv2.imread("stage4/track.jpg"))
        self.assertAlmostEqual(found.x_px, 318, delta=4)
        self.assertAlmostEqual(found.y_px, 204, delta=4)
        self.assertLess(found.radius_px, 40)

    def test_pink_outside_the_plate_is_ignored(self):
        frame = blank()
        cv2.circle(frame, (40, 40), 30, PINK_BGR, -1)
        self.assertIsNone(self.detector.detect(frame))

    def test_small_speck_is_ignored(self):
        frame = blank()
        cv2.circle(frame, (340, 240), 6, PINK_BGR, -1)
        self.assertIsNone(self.detector.detect(frame))

    def test_long_thin_shape_is_ignored(self):
        frame = blank()
        cv2.rectangle(frame, (200, 240), (480, 250), PINK_BGR, -1)
        self.assertIsNone(self.detector.detect(frame))

    def test_ball_cut_by_frame_edge_is_flagged(self):
        frame = blank()
        cv2.circle(frame, (340, 330), 57, PINK_BGR, -1)
        found = self.detector.detect(frame)
        self.assertIsNotNone(found)
        self.assertTrue(found.touches_frame_edge)

    @unittest.skipUnless(os.path.exists(PHOTO), "saved photo not on this machine")
    def test_saved_photo_finds_ball_not_fingers(self):
        frame = cv2.resize(cv2.imread(PHOTO), (640, 360), interpolation=cv2.INTER_AREA)
        found = self.detector.detect(frame)
        self.assertAlmostEqual(found.x_px, 343, delta=3)
        self.assertAlmostEqual(found.y_px, 220, delta=3)
        self.assertAlmostEqual(found.radius_px * 2 / CONFIG["px_per_mm"], 25, delta=1.5)


if __name__ == "__main__":
    unittest.main()
