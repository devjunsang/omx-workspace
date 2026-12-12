"""Left-grasp mode and the default app route, with no ROS or hardware."""

import json
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import pytest

from omx_assembly import real_app
from omx_assembly.controller import Assembly, Outcome, TOP_DOWN_REACH_M
from omx_assembly.real_rig import Stopped
from omx_assembly.skills import PlanError, Skills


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
    assembly.rig.holding_min_rad = {'left': 0.08}
    elapsed = 0.0

    def advance(seconds):
        nonlocal elapsed
        elapsed += seconds

    assembly.rig.time.side_effect = lambda: elapsed
    assembly.rig.step_for.side_effect = advance
    return assembly


def test_left_grasp_runs_once_and_observes_lift(grasp_trial):
    grasp_trial.left.reach.return_value = TOP_DOWN_REACH_M + 0.00034
    assert grasp_trial.run_left_grasp().success
    grasp_trial.left.grasp.assert_called_once_with('female', precheck_path=True,
                                                  before_close=grasp_trial._record_left_preclose)
    grasp_trial.left.place_turned.assert_not_called()
    grasp_trial.left.home.assert_not_called()
    assert grasp_trial.right.mock_calls == []
    assert grasp_trial.rig.wrist_image.call_count == 3
    assert grasp_trial.rig.joints.call_count == 3
    assert grasp_trial.rig.time() == 2.0


@pytest.mark.parametrize('failure', ['missing', 'no_wrist_ik', 'no_grasp_ik', 'missed'])
def test_left_grasp_does_not_handover_or_retry(grasp_trial, failure):
    if failure == 'missing':
        grasp_trial.perceive.return_value = ({}, {})
    elif failure == 'no_wrist_ik':
        grasp_trial.close_look.return_value = object(), {'skipped': 'unreachable tool pose'}
    elif failure == 'no_grasp_ik':
        grasp_trial.left.grasp.side_effect = PlanError('unreachable lift waypoint')
    else:
        grasp_trial.left.grasp.return_value = None
    assert not grasp_trial.run_left_grasp().success
    assert grasp_trial.left.grasp.call_count == int(failure in ('no_grasp_ik', 'missed'))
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
        assert called.kwargs == {'use_grasp_servo': False, 'precheck_path': True,
                                 'before_close': grasp_trial._record_left_preclose}
    else:
        grasp_trial.left.grasp.assert_not_called()


def test_real_grasp_trial_records_before_close_and_reports_when_grasp_is_unverified(grasp_trial):
    grasp_trial.rig.holding_min_rad = {'left': None}

    def finish_grasp(_part, **options):
        options['before_close']()
        return object()

    grasp_trial.left.grasp.side_effect = finish_grasp
    result = grasp_trial.run_left_grasp()
    assert not result.success
    assert 'could not be verified' in result.reason
    assert grasp_trial.rig.wrist_image.call_count == 4
    grasp_trial.log.assert_any_call('left: pre-close wrist image, gripper=0.1000 rad')


@pytest.mark.parametrize('side,part,opening', [('left', 'female', .50), ('right', 'male', .60)])
def test_grasp_uses_the_matching_camera_reference_and_opening(side, part, opening):
    class ReadyToClose(Exception):
        pass

    arm = object.__new__(Skills)
    arm.arm, arm.rig = Mock(), Mock()
    arm.side, arm.open_rad = side, .3
    reference = {'pad_midpoint_px': [410 if side == 'left' else 365, 164 if side == 'left' else 321],
                 'grasp_opening_rad': opening}
    arm.rig.grasp_midpoint_reference = {(side, part): reference}
    arm.choose_roll, arm.go, arm.straight = Mock(return_value=0.0), Mock(), Mock()
    q = np.ones(5)
    arm.solve = Mock(return_value=q)
    origin, point = np.zeros(3), np.array([.03, .08, .025])
    arm._center_on_gripper_reference = Mock(return_value=(point, origin, q))
    before_close = Mock(side_effect=ReadyToClose)
    with patch('omx_assembly.skills.frame_matrix', return_value=(np.zeros(3), np.eye(3))):
        with pytest.raises(ReadyToClose):
            arm.grasp(part, object(), origin, point, 1.4, np.array([0, 1, 0]),
                      use_grasp_servo=False, before_close=before_close)
    arm.rig.gripper.assert_called_once_with(side, opening, 0.3)
    assert arm._center_on_gripper_reference.call_args.args[-1] is reference
    before_close.assert_called_once()


def test_grasp_precheck_rejects_a_bad_waypoint_before_motion():
    arm = object.__new__(Skills)
    arm.arm, arm.rig, arm.go = Mock(), Mock(), Mock()
    arm.choose_roll = Mock(return_value=0.0)
    arm.seed = np.zeros(5)
    seed = arm.seed
    arm.solve = Mock(return_value=np.ones(5))
    arm._straight_ik = Mock(side_effect=[[], PlanError('unreachable lift waypoint')])
    with patch('omx_assembly.skills.frame_matrix', return_value=(np.zeros(3), np.eye(3))):
        with pytest.raises(PlanError, match='unreachable lift waypoint'):
            arm.grasp('female', object(), np.zeros(3), np.array([.03, .08, .025]),
                      1.4, np.array([0, 1, 0]), precheck_path=True)
    assert arm.seed is seed
    arm.rig.gripper.assert_not_called()
    arm.go.assert_not_called()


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
