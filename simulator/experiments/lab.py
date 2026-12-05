"""Deterministic roll-control experiment engine, all internal quantities in SI units."""
from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
import csv
import math
import numpy as np
from simulator.control.pid import PID
from simulator.physics.roll_dynamics import RollPlant
from simulator.experiments.presets import Preset, PRESETS, DT, TORQUE_LIMIT

@dataclass(frozen=True)
class Scenario:
    key: str
    title: str
    duration: float
    initial_angle_deg: float = 0.
    initial_rate_deg_s: float = 0.
    impulse_at: float = -1.
    impulse_rate_deg_s: float = 0.
    bias_at: float = -1.
    bias_end: float = math.inf
    bias_nm: float = 0.
    torque_limit: float = TORQUE_LIMIT
    description: str = ""

SCENARIOS = {
    "impulse": Scenario("impulse", "E1  Impulse recovery", 8, impulse_at=1, impulse_rate_deg_s=75,
                        description="A gyro-rate impulse at 1 s; compare free rotation, P and PD."),
    "recovery": Scenario("recovery", "E2  Initial 20 degree tilt", 8, initial_angle_deg=20,
                         description="Compare P, PD and PID after identical initial tilt."),
    "bias": Scenario("bias", "E3  Constant external torque", 20, bias_at=2, bias_nm=.012,
                     description="A constant torque causes PD offset; integral action removes it."),
    "windup": Scenario("windup", "E4  Saturation and windup", 12, bias_at=1, bias_end=4, bias_nm=.045, torque_limit=.04,
                       description="A sustained disturbance near/above motor limit tests anti-windup."),
}

@dataclass(frozen=True)
class Controller:
    name: str
    kp: float
    ki: float
    kd: float
    anti_windup: bool = True

CONTROLLERS = {
    "OFF": Controller("OFF", 0, 0, 0),
    "P": Controller("P", .16, 0, 0),
    "PD": Controller("PD", .16, 0, .075),
    "PID": Controller("PID", .16, .032, .075),
    "PID no AW": Controller("PID no AW", .16, .032, .075, False),
}
DEFAULT_PAIR = {"impulse": ("OFF", "PD"), "recovery": ("PD", "PID"),
                "bias": ("PD", "PID"), "windup": ("PID no AW", "PID")}


def run(scenario: Scenario, controller: Controller, *, dt: float = DT) -> dict[str, np.ndarray]:
    """Full trace with t=0 through duration. Disturbances applied on fixed grid."""
    if dt <= 0 or abs(round(scenario.duration / dt) * dt - scenario.duration) > 1e-8:
        raise ValueError("duration must be an integer multiple of dt")
    n = round(scenario.duration / dt)
    plant = RollPlant(angle=math.radians(scenario.initial_angle_deg),
                      rate=math.radians(scenario.initial_rate_deg_s))
    pid = PID(controller.kp, controller.ki, controller.kd, scenario.torque_limit)
    columns = ("time", "angle_deg", "rate_deg_s", "target_deg", "torque_nm", "disturbance_nm",
               "p_nm", "i_nm", "d_nm", "integral_rad_s", "saturated")
    data = {key: np.zeros(n + 1) for key in columns}
    no_aw_integral = 0.0
    for k in range(n + 1):
        t = k * dt
        if scenario.impulse_at >= 0 and k == round(scenario.impulse_at / dt):
            plant.rate += math.radians(scenario.impulse_rate_deg_s)
        disturbance = scenario.bias_nm if scenario.bias_at <= t < scenario.bias_end else 0.
        data["time"][k] = t
        data["angle_deg"][k] = math.degrees(plant.angle)
        data["rate_deg_s"][k] = math.degrees(plant.rate)
        data["disturbance_nm"][k] = disturbance
        if k == n:
            continue
        torque = pid.update(0., plant.angle, plant.rate, dt)
        p = controller.kp * (-plant.angle)
        d = -controller.kd * pid.filtered_rate
        if not controller.anti_windup and controller.ki > 0:
            no_aw_integral = max(-pid.integral_limit, min(pid.integral_limit,
                                   no_aw_integral - plant.angle * dt))
            i = controller.ki * no_aw_integral
            pid.last_unsaturated = p + i + d
            torque = max(-scenario.torque_limit, min(scenario.torque_limit, pid.last_unsaturated))
        else:
            i = controller.ki * pid.integral
        data["torque_nm"][k] = torque
        data["p_nm"][k] = p
        data["i_nm"][k] = i
        data["d_nm"][k] = d
        data["integral_rad_s"][k] = (no_aw_integral if not controller.anti_windup else pid.integral)
        data["saturated"][k] = float(abs(pid.last_unsaturated) >= scenario.torque_limit - 1e-12)
        plant.step(torque, disturbance, dt)
    # Last sample is the state at the final time; actuator signals are sample-and-hold.
    for col in ("torque_nm", "p_nm", "i_nm", "d_nm", "integral_rad_s", "saturated"):
        data[col][-1] = data[col][-2]
    return data


def evaluate(trace: dict[str, np.ndarray], scenario: Scenario) -> dict[str, float]:
    t, angle = trace["time"], trace["angle_deg"]
    start = max(0, scenario.impulse_at, scenario.bias_at)
    a = int(round(start / (t[1] - t[0])))
    errors = -angle[a:]
    times = t[a:]
    outside = np.where(np.abs(errors) > 1)[0]
    settling = (float(times[outside[-1] + 1] - start)
                if outside.size and outside[-1] + 1 < len(times)
                else (0. if not outside.size else math.nan))
    tail = angle[max(a, int(len(t) * .9)):]
    return {
        "settle_s_after_event": settling,
        "max_abs_error_deg": float(np.max(np.abs(errors))),
        "final_window_mean_error_deg": float(np.mean(-tail)),
        "IAE_deg_s": float(np.trapezoid(np.abs(errors), times)),
        "effort_nm2_s": float(np.trapezoid(trace["torque_nm"] ** 2, t)),
        "saturation_s": float(np.sum(trace["saturated"][:-1]) * (t[1] - t[0])),
    }


def save_csv(trace: dict[str, np.ndarray], path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(trace)
        writer.writerows(zip(*trace.values()))
