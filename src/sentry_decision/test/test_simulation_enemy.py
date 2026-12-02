import numpy as np
from sentry_decision.simulation_enemy import line_clear


def test_truth_sensor_rejects_occluded_unknown_or_outside_map():
    grid=np.zeros((30,30),dtype=int)
    assert line_clear((1.,1.),(2.,1.),grid,.1,(0.,0.))
    grid[10,15]=100
    assert not line_clear((1.,1.),(2.,1.),grid,.1,(0.,0.))
    grid[10,15]=-1
    assert not line_clear((1.,1.),(2.,1.),grid,.1,(0.,0.))
    assert not line_clear((1.,1.),(5.,1.),grid,.1,(0.,0.))
