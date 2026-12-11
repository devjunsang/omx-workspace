"""Checks on continuous twin paths and the simulator-only image calibration loader."""

import json

import numpy as np
import pytest

from omx_assembly.twin_motion import SIM_MOTION_PROFILES, smooth_setpoints
from omx_assembly.twin_rig import simulated_socket_reference, TwinRig


def test_smooth_joint_path_respects_speed_and_acceleration():
    points = np.array([[0.0, 0.0], [1.5, 0.5], [2.5, 1.0], [2.0, 1.25]])
    limits = np.array([3.84, 1.0])
    dt = 0.002
    samples = smooth_setpoints(points, limits, 8.0, 0.4, dt)
    velocity = np.diff(np.vstack((points[0], samples)), axis=0) / dt
    acceleration = np.diff(velocity, axis=0) / dt
    np.testing.assert_allclose(samples[-1], points[-1])
    assert np.all(np.max(np.abs(velocity), axis=0) <= limits)
    assert np.max(np.abs(acceleration)) <= 8.0
    assert np.all(samples >= points.min(axis=0))
    assert np.all(samples <= points.max(axis=0))
    assert np.all(np.abs(velocity[[0, -1]]) < 0.001)


def test_image_calibration_uses_only_training_references(tmp_path):
    report = tmp_path / 'results.json'
    report.write_text(json.dumps({
        'references': [{'feature': [100, 200, 5000]}, {'feature': [120, 180, 6000]}],
        'evaluation': {'oracle': [{'feature': [500, 600, 9000]}]},
    }))
    reference = simulated_socket_reference(report, np.deg2rad(84))[('left', 'female')]
    assert reference['cx'] == 110
    assert reference['cy'] == 190
    assert reference['area'] == 5500
    assert reference['pitch_deg'] == pytest.approx(84)


def test_guarded_docking_restores_transfer_profile_on_failure():
    rig = object.__new__(TwinRig)
    rig.motion_profile = SIM_MOTION_PROFILES['guarded']
    with pytest.raises(RuntimeError, match='docking failed'):
        with rig.docking_motion():
            assert rig.motion_profile is None
            raise RuntimeError('docking failed')
    assert rig.motion_profile == SIM_MOTION_PROFILES['guarded']
