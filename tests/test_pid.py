import math
import pytest
from simulator.control.pid import PID


def test_p_direction_and_limit():
    pid = PID(2, 0, 0, output_limit=0.1)
    assert pid.update(1, 0, 0, 0.01) == pytest.approx(0.1)
    assert pid.update(-1, 0, 0, 0.01) == pytest.approx(-0.1)


def test_derivative_on_measurement_no_setpoint_kick():
    pid = PID(0, 0, 1, output_limit=10)
    assert pid.update(0, 0, 0, .01) == 0
    assert pid.update(2, 0, 0, .01) == 0
    assert pid.update(2, 0, 1, .01) < 0


def test_conditional_anti_windup():
    pid = PID(10, 1, 0, output_limit=.1)
    for _ in range(1000):
        pid.update(1, 0, 0, .01)
    assert pid.integral == pytest.approx(0)
    # Error of opposite sign should be able to unwind.
    assert pid.update(-1, 0, 0, .01) < 0


def test_integral_corrects_persistent_error():
    pid = PID(0, 2, 0, output_limit=10)
    assert pid.update(1, 0, 0, .1) == pytest.approx(.2)
    assert pid.update(1, 0, 0, .1) == pytest.approx(.4)


def test_reset():
    pid = PID(0, 1, 1, output_limit=10)
    pid.update(1, 0, 1, .01)
    pid.reset()
    assert pid.integral == 0 and pid.filtered_rate == 0


def test_invalid_dt():
    with pytest.raises(ValueError):
        PID(1, 1, 1, .1).update(0, 0, 0, 0)
