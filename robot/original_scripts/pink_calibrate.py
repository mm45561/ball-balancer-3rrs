from picamera2 import Picamera2
import cv2
import numpy as np
import time

picam2 = Picamera2()

config = picam2.create_video_configuration(
    main={"size": (1280, 720), "format": "RGB888"}
)

picam2.configure(config)
picam2.start()

time.sleep(2)

frame = picam2.capture_array()

hsv = cv2.cvtColor(frame, cv2.COLOR_RGB2HSV)

h, w = hsv.shape[:2]

crop = hsv[
    h//2-50:h//2+50,
    w//2-50:w//2+50
]

pixels = crop.reshape(-1, 3)

print("HSV calibration area:")
print("H:", int(np.mean(pixels[:, 0])))
print("S:", int(np.mean(pixels[:, 1])))
print("V:", int(np.mean(pixels[:, 2])))

print("\nMinimum HSV:")
print(np.min(pixels, axis=0))

print("\nMaximum HSV:")
print(np.max(pixels, axis=0))

picam2.stop()
