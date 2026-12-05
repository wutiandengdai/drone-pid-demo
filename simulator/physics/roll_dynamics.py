"""One rotational degree of freedom; no invented gravity-on-roll term.

J * angular_acceleration = controller_torque - b * angular_rate + disturbance.
This is a fixed-altitude, small-angle teaching model, not a flight model.
"""
from dataclasses import dataclass
import math


@dataclass
class RollPlant:
    inertia: float = 0.020  # kg m^2, illustrative
    damping: float = 0.015  # N m s / rad, illustrative
    angle: float = 0.0  # rad
    rate: float = 0.0  # rad/s

    def __post_init__(self) -> None:
        if self.inertia <= 0 or self.damping < 0:
            raise ValueError("inertia must be positive; damping nonnegative")

    def step(self, torque: float, disturbance_torque: float, dt: float) -> None:
        if dt <= 0 or not all(map(math.isfinite, (torque, disturbance_torque, dt))):
            raise ValueError("invalid step")
        # Semi-implicit Euler; stable enough for these documented dt/gains.
        accel = (torque + disturbance_torque - self.damping * self.rate) / self.inertia
        self.rate += accel * dt
        self.angle += self.rate * dt
