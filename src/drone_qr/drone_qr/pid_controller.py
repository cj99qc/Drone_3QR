"""Small, testable PID primitives used by the outer velocity controller."""
import math

class PID:
    def __init__(self, kp=0.8, ki=0.0, kd=0.15, output_limit=0.8,
                 integral_limit=0.8, derivative_tau=0.08):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.output_limit, self.integral_limit = abs(output_limit), abs(integral_limit)
        self.derivative_tau = max(1e-6, derivative_tau)
        self.integral = 0.0; self.derivative = 0.0; self.previous_error = None
    def reset(self):
        self.integral = self.derivative = 0.0; self.previous_error = None
    def step(self, error, dt):
        if not math.isfinite(error): self.reset(); return 0.0
        dt = max(0.0, min(float(dt), 0.25))
        if self.previous_error is not None and dt > 1e-6:
            raw = (error - self.previous_error) / dt
            a = dt / (self.derivative_tau + dt)
            self.derivative += a * (raw - self.derivative)
        self.previous_error = error
        proposed = max(-self.integral_limit, min(self.integral_limit,
                           self.integral + self.ki * error * dt))
        unsat = self.kp * error + proposed + self.kd * self.derivative
        if abs(unsat) <= self.output_limit or error * unsat < 0:
            self.integral = proposed
        return max(-self.output_limit, min(self.output_limit,
                   self.kp * error + self.integral + self.kd * self.derivative))

class SlewLimiter:
    def __init__(self, max_acceleration, initial=0.0):
        self.max_acceleration = abs(max_acceleration); self.value = initial
    def step(self, target, dt):
        if dt <= 0: return self.value
        delta = self.max_acceleration * dt
        self.value += max(-delta, min(delta, target - self.value))
        return self.value
