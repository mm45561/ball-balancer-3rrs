"""A simulated ball on a tilting plate, for testing the controller without hardware."""
import math
import random
from collections import deque

# Acceleration per unit of sin(tilt): g times 5/7 for a solid rolling ball, in mm/s^2.
ROLLING_ACCEL = 9810 * 5 / 7
PLATE_LIMIT_MM = 50


class SimBall:
    """Right and front positions in mm. A side going up pushes the ball away from that side."""

    def __init__(self, x=0.0, y=0.0, delay_s=0.024, noise_mm=0.3, servo_tau_s=0.05, seed=1):
        self.x, self.y = x, y
        self.vx = self.vy = 0.0
        self.roll = self.pitch = 0.0
        self.servo_tau_s = servo_tau_s
        self.noise_mm = noise_mm
        self.delay_s = delay_s
        self.random = random.Random(seed)
        self.history = deque()
        self.time = 0.0

    def step(self, roll_cmd, pitch_cmd, dt):
        self.roll += dt / (self.servo_tau_s + dt) * (roll_cmd - self.roll)
        self.pitch += dt / (self.servo_tau_s + dt) * (pitch_cmd - self.pitch)
        self.vx -= ROLLING_ACCEL * math.sin(math.radians(self.roll)) * dt
        self.vy -= ROLLING_ACCEL * math.sin(math.radians(self.pitch)) * dt
        self.x += self.vx * dt
        self.y += self.vy * dt
        self.time += dt
        self.history.append((self.time, self.x, self.y))

    def fell_off(self):
        return math.hypot(self.x, self.y) > PLATE_LIMIT_MM

    def measure(self):
        """Return the position the camera would report now, late and with noise."""
        while len(self.history) > 1 and self.history[1][0] <= self.time - self.delay_s:
            self.history.popleft()
        _, x, y = self.history[0] if self.history else (0, self.x, self.y)
        return x + self.random.gauss(0, self.noise_mm), y + self.random.gauss(0, self.noise_mm)
