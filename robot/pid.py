"""PID controller with derivative on the measurement, a filter on it, and integral anti-windup."""


class PID:
    def __init__(self, kp, ki, kd, output_limit, integral_limit, derivative_tau_s):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = output_limit
        self.integral_limit = integral_limit
        self.derivative_tau_s = derivative_tau_s
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.last_measurement = None
        self.rate = 0.0

    def update(self, measurement, setpoint, dt):
        """Return the output for one step. The first step after a reset has no derivative kick."""
        error = setpoint - measurement
        if self.last_measurement is not None:
            raw_rate = (measurement - self.last_measurement) / dt
            self.rate += dt / (self.derivative_tau_s + dt) * (raw_rate - self.rate)
        self.last_measurement = measurement

        without_integral = self.kp * error - self.kd * self.rate
        integral = self.integral + self.ki * error * dt
        integral = max(-self.integral_limit, min(self.integral_limit, integral))
        output = without_integral + integral
        # Anti-windup: stop integrating while the output is saturated and error pushes it further.
        if abs(output) < self.output_limit or error * output < 0:
            self.integral = integral
        output = without_integral + self.integral
        return max(-self.output_limit, min(self.output_limit, output))
