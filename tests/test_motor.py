import numpy as np
import pytest
from motor import Motor, closed_loop, simulate, metrics

def test_plant_and_pid_response():
    motor = Motor()
    system = closed_loop(motor, 20, 40, 1)
    assert np.all(np.real(np.roots(system.den)) < 0)
    time, response = simulate(system, duration=20)
    assert abs(response[-1] - 1) < 0.01
    assert metrics(time, response)['settling_seconds_2pct'] is not None

def test_invalid_parameters():
    with pytest.raises(ValueError):
        Motor(inertia=0)
    with pytest.raises(ValueError):
        simulate(Motor().plant(), duration=0)
