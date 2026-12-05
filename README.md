# Drone PID Laboratory — Demo-ready experiments

A **one-axis educational roll simulator**, not a full quadcopter or flight certification tool. The simulation is deterministic and uses **SI units internally**. It intentionally isolates control physics from Pygame visualization. Built on the Week 1 PID/roll physics code; includes the separate Week 1 Arduino sensor/servo diagnostic sketch under `arduino/` (not the completed ball-and-beam controller).

## Quick start

Python 3.10+ recommended:

```bash
python -m venv .venv
source .venv/bin/activate                 # macOS / Linux
# Windows: .venv\\Scripts\\activate
pip install -r requirements.txt
python -m pytest -q
python run_experiments.py
python launch_demo.py
```

If Pygame is unavailable or there's no display, the **headless** `run_experiments.py` generates all PNG/CSV results. On Linux with a desktop, make sure the active graphical session is available to Pygame.

## Live presentation controls

| Input | Action |
|---|---|
| `1` / `2` / `3` / `4` | Select E1 impulse, E2 tilt, E3 bias, E4 windup |
| Click controller label | Cycle OFF → P → PD → PID → PID no AW independently in each pane |
| `Space` | Pause/resume |
| `R` | Reset / replay same initial conditions |
| Left/right when paused | Step by 0.2 seconds |
| Click speed | 0.25×, 0.5×, 1×, 2×, 4× |
| `S` or Export CSV | Save both current traces to `outputs/interactive/` |
| `Esc` | Exit |

The two drone views and two plotted traces share the same replay clock. The plotted **full response** is intentionally available before playback; the bright vertical cursor shows current replay time. Both controllers are re-simulated deterministically when a selection changes.

## Demonstration script (about 5 minutes)

1. **E1**: OFF vs PD, press R. At 1 s an angular-rate impulse is applied. Without control, the body keeps rotating until damped; with PD it returns to zero.
2. **E2**: PD vs PID after the *same* initial 20° tilt. Ask why PD can recover faster. Pause near a PID overshoot.
3. **E3**: PD vs PID under constant disturbance introduced at 2 s. Observe residual offset with PD and integral-based reduction with PID.
4. **E4**: PID no AW vs PID under a time-limited 0.045 Nm disturbance when actuator limit is 0.04 Nm. Emphasize that no controller can exactly reject an external torque larger than its available control authority.
5. Save CSV and show `outputs/metrics.csv` and `outputs/*_comparison.png`.

## Numerical model

`J * roll_acceleration = commanded_torque - damping * roll_rate + disturbance_torque`

Default `J=0.020 kg·m²`, damping `0.015 N·m·s/rad`; control period `dt=0.005s`. No gravity-induced roll torque exists in this one-axis free-rotation model. **Disturbance impulses change angular rate**, while constant disturbance applies an external torque. Motors, propellers, nonlinearities, IMU noise, yaw, pitch and altitude are omitted.

Discrete control: `u = Kp*(target-angle) + Ki*integral(error) - Kd*filtered_rate`.

* PD gains: `(Kp, Ki, Kd)=(0.16, 0, 0.075)`.
* PID: `(0.16, 0.032, 0.075)`.
* Derivative is applied to gyro rate instead of error, avoiding a setpoint derivative kick.
* `PID` uses conditional-integration anti-windup; `PID no AW` computes an independent *unconditioned* (but bounded) error integral and still limits physical torque.
* Gain values are illustrative and **not intended for actual drones**.

## Reproducibility and reporting

`run_experiments.py` writes one CSV per controller/scenario, one PNG with three axes per scenario, and a `metrics.csv` summary. It records P, I and D contributions, torque saturation, angle and roll rate at each simulation time step.

Metrics use absolute angle error relative to target. Settling time is the time after the event (impulse or onset of external torque) when the remaining error stays inside ±1°. A missing settling time is `NaN` and means the trajectory never stays inside that band for the rest of the run. Mean tail error is evaluated over approximately the final 10% of the run. **No meaningful overshoot metric is reported for constant-disturbance cases** because there is no target step. `IAE` measures integrated absolute tracking error. Control effort is the integral of squared torque. During E4 the disturbance is purposely stronger than the maximum commanded torque, so recovery cannot start until the disturbance stops.

## Known scope boundaries

* This is a single roll-angle feedback controller. PX4 normally implements cascaded attitude and angular-rate loops; this project's gains cannot be copied into PX4.
* E4's conditional integration anti-windup is intentionally simple; advanced back-calculation and actuator allocation are not implemented.
* UI replay is precomputed, not a continuous actuator-in-the-loop interactive plant. Comparing controller presets and scenarios recomputes physics from scratch. A live gain slider would require a new experiment definition and retuning protocol.
* Arduino diagnostic sketch is retained from Week 1; no claims of tested hardware or completed ball-beam balancing.
