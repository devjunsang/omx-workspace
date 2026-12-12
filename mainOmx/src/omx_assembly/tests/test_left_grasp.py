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
    arm._approach_grasp_orientation_first = Mock()
    origin, point = np.zeros(3), np.array([.03, .08, .025])
    arm._center_on_gripper_reference = Mock(return_value=(point, origin, q))
    before_close = Mock(side_effect=ReadyToClose)
    with patch('omx_assembly.skills.frame_matrix', return_value=(np.zeros(3), np.eye(3))):
        with pytest.raises(ReadyToClose):
            arm.grasp(part, object(), origin, point, 1.4, np.array([0, 1, 0]),
                      use_grasp_servo=False, before_close=before_close)
    arm.rig.gripper.assert_called_once_with(side, opening, 0.3)
    arm._approach_grasp_orientation_first.assert_called_once()
    assert arm._center_on_gripper_reference.call_args.args[-1] is reference
    before_close.assert_called_once()


def test_grasp_orientation_finishes_at_the_current_xy_before_horizontal_approach():
    arm = object.__new__(Skills)
    arm.arm, arm.side, arm.seed = Mock(), 'left', None
    current = np.zeros(5)
    start = np.array([.06, .04, .15])
    pre = np.array([.12, .18, .09])
    target = np.array([1., 0., 0.])
    turn_q, approach_q = np.ones(5), np.full(5, 2.)
    arm.current = Mock(return_value=current)
    arm.arm.pitch_of.return_value = .7
    arm.solve = Mock(return_value=turn_q)
    arm._straight_ik = Mock(return_value=[approach_q])
    arm.go_path, arm.log = Mock(), Mock()
    with patch('omx_assembly.skills.frame_matrix', return_value=(start, np.eye(3))):
        arm._approach_grasp_orientation_first(pre, 1.4, target, 1.0)
    for call in arm.solve.call_args_list:
        np.testing.assert_array_equal(call.args[0], start)
    np.testing.assert_array_equal(arm.solve.call_args.args[2], target)
    np.testing.assert_array_equal(arm._straight_ik.call_args.args[0], start)
    np.testing.assert_array_equal(arm._straight_ik.call_args.args[1], pre)
    assert arm.go_path.call_count == 2
    assert arm.go_path.call_args_list[0].args[0][-1] is turn_q
    assert arm.go_path.call_args_list[1].args[0][-1] is approach_q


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


@pytest.mark.parametrize('left_only,profile', [(False, None), (True, None), (False, 'v6')])
def test_app_routes_mode_and_finalizes_recording(tmp_path, left_only, profile):
    app = object.__new__(real_app.App)
    if profile is not None:
        app.run_profile = profile
    app.rig = Mock(run_dir=tmp_path, max_speed=0.5)
    app.args = SimpleNamespace(task_num='scripted', task_name='TU_assembly', gravity_ff=False)
    app.config, app.left_grasp_only = {}, left_only
    app.ui, app.write, app.controller_log = Mock(), Mock(), Mock()
    app.version = 'demo-preclose-v1 @ test'
    with patch.object(real_app, 'Assembly') as controller:
        controller.return_value.run.return_value = (Outcome(True), Outcome(True))
        controller.return_value.run_left_grasp.return_value = Outcome(True)
        app.run()
    # Hardware uses one grasp correction (demo pre-close view servo), not the top outline shift.
    controller.assert_called_once_with(app.rig, app.config, log=app.controller_log,
                                       socket_top_outline=False, rough_socket=True,
                                       single_view_fallback=True, pose_free_rim=True,
                                       parallel=True, assembled_min_iou=0.75,
                                       pregrasp=profile != 'v6',
                                       reuse_perception=profile != 'v6')
    app.controller_log.assert_any_call('version demo-preclose-v1 @ test')
    label = 'demo-preclose-v6' if profile == 'v6' else 'demo-preclose-v10'
    app.controller_log.assert_any_call(f'run profile {label}')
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
    assert run['run_profile'] == label


@pytest.mark.parametrize('side,part,pitch', [('left', 'female', 1.48), ('right', 'male', 0.58)])
def test_real_grasp_uses_one_demo_view_correction(side, part, pitch):
    """Hardware setup: orientation first, the demo opening, then the pre-close view servo."""
    from omx_assembly.real_rig import GRASP_OPENING_RAD, GRASP_VIEW_REFERENCE

    class ReadyToClose(Exception):
        pass

    arm = object.__new__(Skills)
    arm.arm, arm.side, arm.open_rad = Mock(), side, .3
    arm.rig = SimpleNamespace(gripper=Mock(), grasp_view_reference=dict(GRASP_VIEW_REFERENCE),
                              grasp_opening_rad=dict(GRASP_OPENING_RAD),
                              orientation_first_approach=True)
    arm.choose_roll, arm.go, arm.straight = Mock(return_value=0.0), Mock(), Mock()
    q = np.ones(5)
    arm.solve = Mock(return_value=q)
    arm._approach_grasp_orientation_first = Mock()
    arm._center_on_gripper_reference = Mock()
    origin, point, rotation = np.zeros(3), np.array([.03, .08, .025]), object()
    arm.servo_grasp = Mock()
    arm.rig.one_shot_view_correction = True
    arm.one_shot_view_correction = Mock(return_value=(point, origin, q))
    with patch('omx_assembly.skills.frame_matrix', return_value=(np.zeros(3), np.eye(3))):
        with pytest.raises(ReadyToClose):
            arm.grasp(part, rotation, origin, point, pitch, np.array([0, 1, 0]),
                      before_close=Mock(side_effect=ReadyToClose))
    arm.rig.gripper.assert_called_once_with(side, GRASP_OPENING_RAD[(side, part)], 0.3)
    arm._approach_grasp_orientation_first.assert_called_once()
    arm.one_shot_view_correction.assert_called_once()
    arm.servo_grasp.assert_not_called()
    arm._center_on_gripper_reference.assert_not_called()
    arm.go.assert_not_called()


def test_real_ui_shows_the_grasp_profile_version():
    version = real_app.software_version()
    assert version.startswith('demo-preclose-v10')


def _one_shot_arm(cx, area=119306):
    arm = object.__new__(Skills)
    arm.arm, arm.side, arm.seed, arm.log = Mock(), 'left', None, Mock()
    arm.rig = SimpleNamespace(step_for=Mock(), wrist_image=Mock(), config={},
                              grasp_view_reference={('left', 'female'): {'cx': 378.0, 'area': 119306}})
    arm.current = Mock(return_value=np.zeros(5))
    arm.solve = Mock(return_value=np.full(5, 2.))
    arm._straight_ik = Mock(return_value=[])
    arm.straight = Mock()
    jac = np.array([[-1000.0, 0.0], [0.0, 1000.0]])  # moving +x by 1 mm: block -1 px... per mm
    patches = [patch('omx_assembly.wrist.undistort', return_value=None),
               patch('omx_assembly.wrist.wrist_camera', return_value=None),
               patch('omx_assembly.wrist.block_blob', return_value=(cx, 100.0, 0.0, area)),
               patch('omx_assembly.wrist.pixel_jacobian', return_value=(jac * 10, 0.0))]
    return arm, patches


@pytest.mark.parametrize('cx,expected_mm', [(378.0 + 70, 7.0), (378.0 + 400, 10.0), (378.0 - 50, -5.0)])
def test_one_shot_correction_moves_once_along_the_closing_axis(cx, expected_mm):
    arm, patches = _one_shot_arm(cx)
    point, origin, q = np.array([.1, .0, .025]), np.array([.1, .0, .0135]), np.ones(5)
    closing = np.array([-1.0, 0.0, 0.0])
    for p in patches:
        p.start()
    try:
        new_point, new_origin, _ = arm.one_shot_view_correction('female', origin, point, 1.48,
                                                                closing, q)
    finally:
        for p in patches:
            p.stop()
    # block x error +70 px, image x moves -(-10000 px/m * -1) = ... along closing (-x World)
    np.testing.assert_allclose(1000 * (new_point - point)[:2], [-expected_mm, 0.0], atol=1e-6)
    np.testing.assert_allclose(new_origin - origin, new_point - point)
    arm.straight.assert_called_once()


@pytest.mark.parametrize('cx,area', [(378.0 + 10, 119306), (378.0 + 90, 30000)])
def test_one_shot_correction_keeps_the_plan_when_close_or_unlike_the_demos(cx, area):
    arm, patches = _one_shot_arm(cx, area)
    point = np.array([.1, .0, .025])
    for p in patches:
        p.start()
    try:
        new_point, _, _ = arm.one_shot_view_correction('female', np.zeros(3), point, 1.48,
                                                       np.array([1.0, 0.0, 0.0]), np.ones(5))
    finally:
        for p in patches:
            p.stop()
    np.testing.assert_array_equal(new_point, point)
    arm.straight.assert_not_called()


def _socket(xy_offset, yaw, status, up):
    from omx_assembly.controller import SOCKET_TARGET_XY
    return SimpleNamespace(opening={'status': status, 'up': up},
                           position_m=[*(SOCKET_TARGET_XY + xy_offset), 0.0], yaw_rad=yaw)


@pytest.mark.parametrize('rough,placed,offset,yaw_deg,status,up,ready', [
    (False, False, [.010, 0], 0, 'seen', True, False),   # strict: 10 mm is too far
    (True, False, [.010, 0], 0, 'seen', True, True),     # rough: 10 mm accepted
    (True, False, [.040, 0], 0, 'seen', True, False),    # rough: 40 mm still too far
    (True, False, [0, 0], 10, 'seen', True, True),       # rough: 10 deg accepted
    (True, False, [0, 0], 90, 'seen', True, True),       # rough: any yaw (right adapts)
    (False, False, [0, 0], 10, 'seen', True, False),     # strict: 10 deg too far
    (True, False, [0, 0], 0, 'hidden', False, False),    # not placed by us: must see it up
    (True, True, [0, 0], 0, 'hidden', False, True),      # placed opening-up by us: trusted
    (True, True, [0, 0], 0, 'seen', False, False),       # seen facing elsewhere: never trusted
])
def test_rough_socket_acceptance(rough, placed, offset, yaw_deg, status, up, ready):
    import math
    assembly = object.__new__(Assembly)
    assembly.rough_socket, assembly.socket_placed_up = rough, placed
    assembly.socket_pose = None
    assembly.socket_target_yaw = Mock(return_value=0.0)
    female = _socket(np.array(offset), math.radians(yaw_deg), status, up)
    assert assembly.socket_ready(female) is ready


@pytest.mark.parametrize('closing,expected', [
    ([1.0, 0.0, 0.0], [0.0, 0.008]),   # closing across the radial: full 8 mm outward
    ([0.0, 1.0, 0.0], [0.0, 0.0]),     # closing along the radial: fingers centre it, no shift
])
def test_reach_further_moves_the_grasp_point_outward_across_the_closing_axis(closing, expected):
    arm = object.__new__(Skills)
    arm.side, arm.log = 'left', Mock()
    arm.arm = Mock()
    arm.arm.radial.return_value = np.array([0.0, 1.0])
    arm.rig = SimpleNamespace(grasp_reach_extra_m={('left', 'female'): 0.008})
    point = np.array([.1, .1, .025])
    moved = arm._reach_further('female', point, np.array(closing))
    np.testing.assert_allclose(moved - point, [*expected, 0.0], atol=1e-12)
    np.testing.assert_array_equal(arm._reach_further('male', point, np.array(closing)), point)


def test_real_speed_matches_the_twin():
    from omx_assembly.real_rig import DEFAULT_MAX_SPEED_RAD_S
    from omx_assembly.twin_rig import MAX_JOINT_SPEED_RAD_S
    assert DEFAULT_MAX_SPEED_RAD_S == MAX_JOINT_SPEED_RAD_S
