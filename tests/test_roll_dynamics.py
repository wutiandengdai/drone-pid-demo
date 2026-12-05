import math
import pytest
from simulator.physics.roll_dynamics import RollPlant
from simulator.experiments.presets import PRESETS, run, summary, TORQUE_LIMIT


def test_no_torque_does_not_spontaneously_fall():
    plant = RollPlant(angle=math.radians(20))
    for _ in range(200):
        plant.step(0, 0, .005)
    assert plant.angle == pytest.approx(math.radians(20))


def test_positive_torque_increases_roll_angle():
    plant = RollPlant()
    plant.step(.01, 0, .005)
    assert plant.angle > 0 and plant.rate > 0


def test_pd_better_settling_than_p():
    p = summary(run(PRESETS[1]))
    pd = summary(run(PRESETS[2]))
    assert abs(pd["final_error_deg"]) < abs(p["final_error_deg"])
    assert pd["settling_time_s_1deg"] < p["settling_time_s_1deg"]


def test_pid_removes_constant_disturbance_better_than_pd():
    disturbance = lambda t: .012 if t >= 1 else 0.0
    pd = run(PRESETS[2], duration=16, initial_angle=0, disturbance=disturbance)
    pid = run(PRESETS[3], duration=16, initial_angle=0, disturbance=disturbance)
    assert abs(pid["angle_deg"][-1]) < abs(pd["angle_deg"][-1]) / 4
    assert max(abs(pid["torque_nm"])) <= TORQUE_LIMIT + 1e-12
