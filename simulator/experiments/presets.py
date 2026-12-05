"""Reproducible experiments. All gains illustrative, not aircraft-safe tuning."""
from dataclasses import dataclass
from typing import Callable
import math
import numpy as np
from simulator.control.pid import PID
from simulator.physics.roll_dynamics import RollPlant

DT = 0.005
DURATION = 8.0
START_ANGLE = math.radians(20.0)
TORQUE_LIMIT = 0.12

@dataclass(frozen=True)
class Preset:
    name: str
    kp: float
    ki: float
    kd: float

PRESETS = (
    Preset("No controller", 0.0, 0.0, 0.0),
    Preset("P", 0.16, 0.0, 0.0),
    Preset("PD", 0.16, 0.0, 0.075),
    Preset("PID", 0.16, 0.032, 0.075),
)


def run(preset: Preset, *, duration: float = DURATION,
        initial_angle: float = START_ANGLE, initial_rate: float = 0.0,
        disturbance: Callable[[float], float] | None = None,
        target: Callable[[float], float] | None = None) -> dict[str, np.ndarray]:
    if duration <= 0 or abs(duration / DT - round(duration / DT)) > 1e-8:
        raise ValueError("duration must be a positive multiple of DT")
    plant = RollPlant(angle=initial_angle, rate=initial_rate)
    pid = PID(preset.kp, preset.ki, preset.kd, output_limit=TORQUE_LIMIT)
    n = round(duration / DT)
    data = {k: np.zeros(n + 1, dtype=float) for k in
            ("time", "angle_deg", "rate_deg_s", "torque_nm", "disturbance_nm", "target_deg", "integral")}
    for k in range(n + 1):
        t = k * DT
        target_angle = target(t) if target is not None else 0.0
        disturbance_torque = disturbance(t) if disturbance is not None else 0.0
        data["time"][k] = t
        data["angle_deg"][k] = math.degrees(plant.angle)
        data["rate_deg_s"][k] = math.degrees(plant.rate)
        data["target_deg"][k] = math.degrees(target_angle)
        data["disturbance_nm"][k] = disturbance_torque
        data["integral"][k] = pid.integral
        if k < n:
            torque = pid.update(target_angle, plant.angle, plant.rate, DT)
            data["torque_nm"][k] = torque
            plant.step(torque, disturbance_torque, DT)
    data["torque_nm"][-1] = data["torque_nm"][-2]
    return data


def settling_time(time: np.ndarray, error_deg: np.ndarray, tol_deg: float = 1.0) -> float:
    """First time after which all remaining samples stay within tolerance."""
    outside = np.flatnonzero(np.abs(error_deg) > tol_deg)
    return 0.0 if outside.size == 0 else (float(time[outside[-1] + 1]) if outside[-1] + 1 < len(time) else math.nan)


def summary(result: dict[str, np.ndarray]) -> dict[str, float]:
    err = result["target_deg"] - result["angle_deg"]
    return {
        "final_error_deg": float(err[-1]),
        "max_absolute_angle_deg": float(np.max(np.abs(result["angle_deg"]))),
        "settling_time_s_1deg": settling_time(result["time"], err),
        "peak_abs_torque_nm": float(np.max(np.abs(result["torque_nm"]))),
    }
