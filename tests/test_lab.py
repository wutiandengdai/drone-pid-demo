import math
import numpy as np
from simulator.experiments.lab import SCENARIOS, CONTROLLERS, run, evaluate


def test_deterministic():
    a=run(SCENARIOS['recovery'],CONTROLLERS['PD'])
    b=run(SCENARIOS['recovery'],CONTROLLERS['PD'])
    for k in a: np.testing.assert_array_equal(a[k],b[k])


def test_trace_alignment_and_limits():
    for scene in SCENARIOS.values():
        for control in CONTROLLERS.values():
            d=run(scene,control)
            assert abs(d['time'][-1]-scene.duration)<1e-8
            assert len(set(map(len,d.values()))) == 1
            assert np.isfinite(d['angle_deg']).all()
            assert np.max(np.abs(d['torque_nm'])) <= scene.torque_limit+1e-9


def test_pd_vs_pid_under_constant_torque():
    scene=SCENARIOS['bias']
    pd=evaluate(run(scene,CONTROLLERS['PD']),scene)
    pid=evaluate(run(scene,CONTROLLERS['PID']),scene)
    assert abs(pid['final_window_mean_error_deg']) < abs(pd['final_window_mean_error_deg'])


def test_off_does_not_restore_tilt():
    off=run(SCENARIOS['recovery'],CONTROLLERS['OFF'])
    np.testing.assert_allclose(off['angle_deg'],20)


def test_no_aw_differs_under_saturation():
    scene=SCENARIOS['windup']
    a=run(scene,CONTROLLERS['PID'])
    b=run(scene,CONTROLLERS['PID no AW'])
    assert np.max(np.abs(a['integral_rad_s']-b['integral_rad_s'])) > 1e-3


def test_early_impulse():
    trace=run(SCENARIOS['impulse'],CONTROLLERS['OFF'])
    assert trace['angle_deg'][0]==0
    assert trace['rate_deg_s'][200] > 70
