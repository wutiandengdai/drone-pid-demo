"""Discrete PID in SI units, using derivative on measurement.

Controller output is torque (N m); angle is in radians; time is seconds.
D is based on measured angular rate to avoid derivative kick on target steps.
"""
from dataclasses import dataclass, field
import math


@dataclass
class PID:
    kp: float
    ki: float
    kd: float
    output_limit: float
    integral_limit: float = 5.0  # radians * seconds, magnitude
    derivative_filter_tau: float = 0.025  # seconds; 0 disables filtering
    integral: float = field(default=0.0, init=False)
    filtered_rate: float = field(default=0.0, init=False)
    _rate_initialized: bool = field(default=False, init=False)
    last_unsaturated: float = field(default=0.0, init=False)
    last_output: float = field(default=0.0, init=False)

    def __post_init__(self) -> None:
        if min(self.kp, self.ki, self.kd, self.output_limit,
               self.integral_limit, self.derivative_filter_tau) < 0:
            raise ValueError("Gains, limits, and filter time must be nonnegative")
        if self.output_limit == 0:
            raise ValueError("output_limit must be positive")

    def reset(self) -> None:
        self.integral = 0.0
        self.filtered_rate = 0.0
        self._rate_initialized = False
        self.last_unsaturated = 0.0
        self.last_output = 0.0

    def update(self, target_angle: float, measured_angle: float,
               measured_rate: float, dt: float) -> float:
        if not (math.isfinite(dt) and dt > 0):
            raise ValueError("dt must be finite and > 0")
        if not all(map(math.isfinite, (target_angle, measured_angle, measured_rate))):
            raise ValueError("measurements and target must be finite")

        # Low-pass filtered gyro rate (avoids D kick on setpoint changes).
        if not self._rate_initialized:
            self.filtered_rate = measured_rate
            self._rate_initialized = True
        else:
            alpha = dt / (self.derivative_filter_tau + dt)
            self.filtered_rate += alpha * (measured_rate - self.filtered_rate)

        error = target_angle - measured_angle
        p = self.kp * error
        d = -self.kd * self.filtered_rate
        # Try candidate integral. Reject accumulation that drives saturation
        # further in the same direction (conditional integration anti-windup).
        proposed_i = max(-self.integral_limit,
                         min(self.integral_limit, self.integral + error * dt))
        candidate = p + self.ki * proposed_i + d
        if (candidate > self.output_limit and error > 0) or (candidate < -self.output_limit and error < 0):
            pass
        else:
            self.integral = proposed_i
        self.last_unsaturated = p + self.ki * self.integral + d
        self.last_output = max(-self.output_limit, min(self.output_limit, self.last_unsaturated))
        return self.last_output
