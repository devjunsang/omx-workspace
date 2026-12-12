"""Left-grasp mode and the default app route, with no ROS or hardware."""

import json
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest

from omx_assembly import real_app
from omx_assembly.controller import Assembly, Outcome, TOP_DOWN_REACH_M
from omx_assembly.real_rig import Stopped


@pytest.fixture
def grasp_trial():
    assembly = object.__new__(Assembly)
    assembly.socket_top_outline = False
    socket = object()
    assembly.perceive = Mock(return_value=({'female': socket}, {}))
    assembly.close_look = Mock(return_value=(socket, {}))
    assembly._grasp_point = Mock()
    assembly._socket_grasp = Mock(return_value=(('female',), None, True))
    assembly.left = Mock()
    assembly.left.reach.return_value = TOP_DOWN_REACH_M - 0.01
    assembly.right = Mock()
    assembly.log = Mock()
    assembly.rig = Mock()
    assembly.rig.joints.return_value = (None, 0.1)
    elapsed = 0.0

    def advance(seconds):
        nonlocal elapsed
        elapsed += seconds

    assembly.rig.time.side_effect = lambda: elapsed
    assembly.rig.step_for.side_effect = advance
    return assembly


def test_left_grasp_runs_once_and_observes_lift(grasp_trial):
    assert grasp_trial.run_left_grasp().success
    grasp_trial.left.grasp.assert_called_once_with('female')
    grasp_trial.left.place_turned.assert_not_called()
    grasp_trial.left.home.assert_not_called()
    assert grasp_trial.right.mock_calls == []
    assert grasp_trial.rig.wrist_image.call_count == 3
    assert grasp_trial.rig.joints.call_count == 3
    assert grasp_trial.rig.time() == 2.0


@pytest.mark.parametrize('failure', ['missing', 'out_of_reach', 'refined_out_of_reach', 'missed'])
def test_left_grasp_does_not_handover_or_retry(grasp_trial, failure):
    if failure == 'missing':
        grasp_trial.perceive.return_value = ({}, {})
    elif failure == 'out_of_reach':
        grasp_trial.left.reach.return_value = TOP_DOWN_REACH_M + 0.01
    elif failure == 'refined_out_of_reach':
        grasp_trial.left.reach.side_effect = [TOP_DOWN_REACH_M - 0.01, TOP_DOWN_REACH_M + 0.01]
    else:
        grasp_trial.left.grasp.return_value = None
    assert not grasp_trial.run_left_grasp().success
    assert grasp_trial.left.grasp.call_count == int(failure == 'missed')
    assert grasp_trial.right.mock_calls == []
    grasp_trial.rig.wrist_image.assert_not_called()


def test_left_grasp_observation_honors_stop(grasp_trial):
    grasp_trial.rig.joints.side_effect = [(None, 0.1), Stopped('operator STOP')]
    with pytest.raises(Stopped, match='operator STOP'):
        grasp_trial.run_left_grasp()
    grasp_trial.rig.wrist_image.assert_called_once_with('left')
    grasp_trial.left.grasp.assert_called_once()


@pytest.mark.parametrize('observed', [False, True])
def test_top_outline_mode_requires_detection_and_uses_refined_socket(grasp_trial, observed):
    grasp_trial.socket_top_outline = True
    coarse = grasp_trial.perceive.return_value[0]['female']
    refined = object()
    origin, point = np.array([.03, .08, 0.]), np.array([.03, .08, .025])
    rotation, closing = object(), object()
    args = ('female', rotation, origin, point, 1.4, closing)
    grasp_trial._socket_grasp.return_value = args, None, True
    grasp_trial.close_look.return_value = refined, {}
    delta = np.array([.002, -.001])
    with patch('omx_assembly.wrist.look_at_socket_outline',
               return_value=(None, None, delta if observed else None)) as look:
        assert grasp_trial.run_left_grasp().success == observed
    grasp_trial.close_look.assert_called_once_with(grasp_trial.left, coarse)
    grasp_trial._socket_grasp.assert_called_once_with(refined)
    look.assert_called_once_with(grasp_trial.left, rotation, origin, point)
    if observed:
        grasp_trial.left.grasp.assert_called_once()
        called = grasp_trial.left.grasp.call_args
        np.testing.assert_allclose(called.args[2], origin + np.r_[delta, 0.0])
        np.testing.assert_allclose(called.args[3], point + np.r_[delta, 0.0])
        assert called.kwargs == {'use_grasp_servo': False}
    else:
        grasp_trial.left.grasp.assert_not_called()


@pytest.mark.parametrize('left_only, sides', [(False, {'left', 'right'}), (True, {'left'})])
def test_app_homes_only_selected_arms(left_only, sides):
    app = object.__new__(real_app.App)
    app.rig, app.ui, app.write = Mock(), Mock(), Mock()
    app.left_grasp_only = left_only
    app.home()
    goals, _, grippers = app.rig.move.call_args.args
    assert set(goals) == sides
    assert set(grippers) == sides


@pytest.mark.parametrize('left_only', [False, True])
def test_app_routes_mode_and_finalizes_recording(tmp_path, left_only):
    app = object.__new__(real_app.App)
    app.rig = Mock(run_dir=tmp_path, max_speed=0.5)
    app.args = SimpleNamespace(task_num='scripted', task_name='TU_assembly', gravity_ff=False)
    app.config, app.left_grasp_only = {}, left_only
    app.ui, app.write, app.controller_log = Mock(), Mock(), Mock()
    with patch.object(real_app, 'Assembly') as controller:
        controller.return_value.run.return_value = (Outcome(True), Outcome(True))
        controller.return_value.run_left_grasp.return_value = Outcome(True)
        app.run()
    controller.assert_called_once_with(app.rig, app.config, log=app.controller_log,
                                       socket_top_outline=True)
    assert controller.return_value.run.call_count == int(not left_only)
    assert controller.return_value.run_left_grasp.call_count == int(left_only)
    assert app.rig.stop.call_count == int(left_only)
    task_name = app.rig.start_recording.call_args.args[1]
    assert task_name == ('TU_assembly_left_grasp' if left_only else 'TU_assembly')
    app.rig.finish_recording.assert_called_once()
    app.ui.assert_called_once_with(app.disconnect)
    run = json.loads((tmp_path / 'run.json').read_text())
    assert run['reason'] == 'completed'
    assert (run['outcome']['right'] == 'not run') == left_only
