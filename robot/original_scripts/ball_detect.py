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

print("Camera started.")
print("Looking for pink ball...")
print("Press Ctrl+C to stop.")

try:
    while True:
        frame = picam2.capture_array()

        hsv = cv2.cvtColor(frame, cv2.COLOR_RGB2HSV)

        # Pink range measured from the real camera
        lower_pink = np.array([115, 160, 50])
        upper_pink = np.array([145, 255, 220])

        mask = cv2.inRange(hsv, lower_pink, upper_pink)

        # Clean small noise
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        ball_found = False

        if contours:
            # Test contours from largest to smallest
            contours = sorted(contours, key=cv2.contourArea, reverse=True)

            for contour in contours:

                area = cv2.contourArea(contour)

                # Ignore very small regions
                if area < 1000:
                    continue

                perimeter = cv2.arcLength(contour, True)

                if perimeter == 0:
                    continue

                # Circularity:
                # 1.0 = perfect circle
                circularity = 4 * np.pi * area / (perimeter * perimeter)

                # Bounding box
                x, y, w, h = cv2.boundingRect(contour)

                if w == 0 or h == 0:
                    continue

                aspect_ratio = w / h

                # Accept approximately circular objects
                if circularity < 0.45:
                    continue

                if aspect_ratio < 0.55 or aspect_ratio > 1.8:
                    continue

                M = cv2.moments(contour)

                if M["m00"] == 0:
                    continue

                center_x = int(M["m10"] / M["m00"])
                center_y = int(M["m01"] / M["m00"])

                ((cx, cy), radius) = cv2.minEnclosingCircle(contour)

                print(
                    f"BALL DETECTED | "
                    f"X={center_x} Y={center_y} "
                    f"Radius={radius:.1f} "
                    f"Area={area:.0f} "
                    f"Circularity={circularity:.2f}"
                )

                ball_found = True
                break

        if not ball_found:
            print("No ball detected.")

        time.sleep(0.1)

except KeyboardInterrupt:
    print("\nStopping...")

finally:
    picam2.stop()
    print("Camera stopped.")
