from picamera2 import Picamera2
import cv2
import numpy as np
import subprocess
import time

WIDTH = 1280
HEIGHT = 720
FPS = 30

picam2 = Picamera2()

config = picam2.create_video_configuration(
    main={"size": (WIDTH, HEIGHT), "format": "RGB888"}
)

picam2.configure(config)
picam2.start()

time.sleep(2)

ffmpeg = subprocess.Popen(
    [
        "ffmpeg",
        "-loglevel", "error",
        "-f", "rawvideo",
        "-pix_fmt", "rgb24",
        "-s", f"{WIDTH}x{HEIGHT}",
        "-r", str(FPS),
        "-i", "-",
        "-an",
        "-c:v", "libx264",
        "-preset", "ultrafast",
        "-tune", "zerolatency",
        "-pix_fmt", "yuv420p",
        "-f", "mpegts",
        "tcp://0.0.0.0:8888?listen=1"
    ],
    stdin=subprocess.PIPE
)

print("Camera + OpenCV + streaming started.")
print("Waiting for laptop...")
print("Press Ctrl+C to stop.")

try:
    while True:
        frame = picam2.capture_array()

        hsv = cv2.cvtColor(frame, cv2.COLOR_RGB2HSV)

        lower_pink = np.array([115, 160, 50])
        upper_pink = np.array([145, 255, 220])

        mask = cv2.inRange(hsv, lower_pink, upper_pink)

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
            contours = sorted(
                contours,
                key=cv2.contourArea,
                reverse=True
            )

            for contour in contours:
                area = cv2.contourArea(contour)

                if area < 1000:
                    continue

                perimeter = cv2.arcLength(contour, True)

                if perimeter == 0:
                    continue

                circularity = (
                    4 * np.pi * area /
                    (perimeter * perimeter)
                )

                x, y, w, h = cv2.boundingRect(contour)

                if w == 0 or h == 0:
                    continue

                aspect_ratio = w / h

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

                center = (center_x, center_y)
                radius_int = int(radius)

                # Draw detection circle
                cv2.circle(
                    frame,
                    (int(cx), int(cy)),
                    radius_int,
                    (0, 255, 0),
                    4
                )

                # Draw center point
                cv2.circle(
                    frame,
                    center,
                    8,
                    (255, 0, 0),
                    -1
                )

                # Draw coordinates
                cv2.putText(
                    frame,
                    f"BALL DETECTED",
                    (center_x - 120, center_y - radius_int - 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.9,
                    (0, 255, 0),
                    2
                )

                cv2.putText(
                    frame,
                    f"X={center_x} Y={center_y}",
                    (center_x - 100, center_y + radius_int + 35),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (255, 255, 255),
                    2
                )

                ball_found = True
                break

        if not ball_found:
            cv2.putText(
                frame,
                "NO BALL DETECTED",
                (30, 50),
                cv2.FONT_HERSHEY_SIMPLEX,
                1.0,
                (0, 0, 255),
                3
            )

        ffmpeg.stdin.write(frame.tobytes())

except KeyboardInterrupt:
    print("\nStopping...")

finally:
    try:
        ffmpeg.stdin.close()
    except:
        pass

    ffmpeg.terminate()
    picam2.stop()

    print("Camera stopped.")
