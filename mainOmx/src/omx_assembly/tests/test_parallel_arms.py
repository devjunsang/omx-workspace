"""Both arms at once on hardware: layout condition, concurrency, own-arm commands only."""
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from omx_assembly import controller as ctl
from omx_assembly.controller import Assembly, NeedsOtherArm, Outcome
from omx_assembly import real_rig
from omx_assembly.real_rig import RealRig

LEFT_BASE, RIGHT_BASE = np.array([-0.206, -0.2]), np.array([0.206, -0.2])


def _arm(side, base):
    arm = Mock()
    arm.side = side
    arm.reach = lambda p: float(np.linalg.norm(np.asarray(p[:2]) - base))
    return arm


def _assembly():
    a = object.__new__(Assembly)
    a.left, a.right = _arm('left', LEFT_BASE), _arm('right', RIGHT_BASE)
    a._phase = threading.local()
    a._grasp_point = lambda block: np.r_[block.position_m[:2], 0.02]
    a.log = Mock()
    return a


def _blocks(f_xy, m_xy):
    return {'female': SimpleNamespace(position_m=[*f_xy, 0.0]),
            'male': SimpleNamespace(position_m=[*m_xy, 0.0], head_center_m=[*m_xy, 0.0])}


@pytest.mark.parametrize('f_xy,m_xy,ok', [
    ((-0.10, -0.02), (0.10, -0.02), True),     # each on its own side, 200 mm apart
    ((0.10, -0.02), (-0.10, -0.02), False),    # swapped sides
    ((-0.05, -0.02), (0.03, -0.02), False),    # only 80 mm apart
    ((-0.10, -0.02), (0.005, -0.072), False),  # T on the docking spot
])
def test_parallel_only_when_blocks_sit_on_their_own_sides_apart(f_xy, m_xy, ok):
    assert _assembly().parallel_ready(_blocks(f_xy, m_xy))[0] is ok


def test_parallel_phase_runs_both_arms_at_once_and_routes_the_right_arm():
    a = _assembly()
    a.perceive = Mock(return_value=(_blocks((-0.1, -0.02), (0.1, -0.02)), {}))
    routed, both = [], threading.Barrier(2, timeout=2)
    a.rig = SimpleNamespace(acting_as=lambda side: _Route(routed, side))

    def socket():
        both.wait()  # deadlocks (BrokenBarrierError) unless the other arm runs meanwhile
        assert a._solo() == 'left'
        return Outcome(True, ['socket ready'])

    def staging():
        both.wait()
        assert a._solo() == 'right'
        return Outcome(True, ['T staged'])

    a.run_socket, a.prepare_male = socket, staging
    left = a._run_parallel_phase()
    assert left.success
    assert sorted(routed) == ['left', 'right']
    assert a._solo() is None


def test_a_step_needing_the_other_arm_is_finished_afterwards_one_arm_at_a_time():
    a = _assembly()
    a.perceive = Mock(return_value=(_blocks((-0.1, -0.02), (0.1, -0.02)), {}))
    a.rig = SimpleNamespace()
    calls = []

    def socket():
        calls.append(a._solo())
        if a._solo():
            raise NeedsOtherArm('left: the socket needs the right arm')
        return Outcome(True, ['socket ready'])

    a.run_socket = socket
    a.prepare_male = Mock(return_value=Outcome(True, ['T staged']))
    assert a._run_parallel_phase().success
    assert calls == ['left', None]  # retried after both workers ended, no solo arm


def test_recover_in_a_parallel_phase_moves_only_its_own_arm():
    a = _assembly()
    a._phase.side = 'right'
    a.recover()
    a.right.home.assert_called_once()
    a.left.home.assert_not_called()


class _Route:
    def __init__(self, log, side):
        self.log, self.side = log, side

    def __enter__(self):
        self.log.append(self.side)

    def __exit__(self, *exc):
        return False


def _rig():
    rig = object.__new__(RealRig)
    rig.command = np.zeros(12)
    rig.command_lock, rig._local = threading.Lock(), threading.local()
    rig.max_speed, rig.envelope = 1.0, np.tile([-10.0, 10.0], (5, 1))
    rig.step_for = lambda s: None
    rig.sent = []

    def call(request):
        rig.sent.append(request)
        return {'stopped': None}
    rig._call = call
    return rig


def test_a_move_sends_only_its_own_arm_even_if_the_other_arm_moved_meanwhile():
    rig = _rig()
    rig.command[6:11] = 0.3  # the right arm's worker moved since this thread looked
    rig._play(np.r_[np.full(5, 0.2), 0.0, np.zeros(6)], None, start=np.zeros(12),
              sides={'left'})
    points = rig.sent[-1]['points']
    assert list(points) == ['left']
    np.testing.assert_allclose(rig.command[6:11], 0.3)  # right slice untouched
    np.testing.assert_allclose(rig.command[:5], 0.2)


def test_acting_as_routes_calls_through_the_right_connection():
    rig = object.__new__(RealRig)
    rig._local = threading.local()
    rig.call_lock, rig.right_call_lock = threading.Lock(), threading.Lock()
    rig.connection, rig.right_connection = Mock(), Mock()
    rig.connection.recv.return_value = rig.right_connection.recv.return_value = {'ok': True}
    rig._call({'op': 'state'})
    with rig.acting_as('right'):
        rig._call({'op': 'state'})
    assert rig.connection.send.call_count == 1
    assert rig.right_connection.send.call_count == 1


def test_parallel_workers_reuse_the_first_perception_and_the_dock_reuses_the_left_look():
    a = _assembly()
    a.rig = SimpleNamespace()
    a.cameras, a.config = {}, {'mat_m': [0, 0, 0]}
    first = (_blocks((-0.1, -0.02), (0.1, -0.02)), {'rejected': []})
    computed = []

    def detect(*args):
        computed.append(1)
        return [], {'rejected': []}

    ctl.detect_blocks, original = detect, ctl.detect_blocks
    try:
        a.perceive = Mock(return_value=first)  # the phase's own first look
        a.perceive = Assembly.perceive.__get__(a)  # workers use the real perceive
        a._reuse = {}
        a.found, a.socket_x_radial = {}, True
        a.head_axis_wants_x_radial = Mock(return_value=None)
        a.rig.images = Mock(return_value={})

        def socket():
            found, _ = a.perceive()  # reused, no detection
            assert found is first[0]
            a._last_perception['left'] = (found, {}, time.monotonic() + 1)
            return Outcome(True, ['socket ready'])

        def staging():
            found, _ = a.perceive()
            assert found is first[0]
            return Outcome(True, ['T staged'])

        a.run_socket, a.prepare_male = socket, staging
        a._last_perception = {}
        a._reuse = {}
        orig_perceive = a.perceive
        calls = {'n': 0}

        def phase_perceive():
            calls['n'] += 1
            return first if calls['n'] == 1 else orig_perceive()
        a.perceive = phase_perceive
        assert a._run_parallel_phase().success
    finally:
        ctl.detect_blocks = original
    assert computed == []
    assert a._reuse.get('main') is not None and a._skip_first_check


def test_real_rig_paces_moves_faster_than_before():
    from omx_assembly import real_rig
    assert real_rig.SETTLE_S < 0.15 and real_rig.GRIPPER_SETTLE_S < 0.2
    assert real_rig.PRECISE_ITERATIONS_REAL == 2


def test_small_moves_skip_the_long_ramp_and_stay_under_the_bridge_tick_limit():
    from omx_assembly import real_rig
    rig = _rig()
    rig._play(np.r_[np.full(5, 0.01), 0.0, np.zeros(6)], 0.1, start=np.zeros(12), sides={'left'})
    rows = np.asarray(rig.sent[-1]['points']['left'])
    assert len(rows) <= 12  # about 0.11 s at 100 Hz (was >= 0.36 s)
    assert np.abs(np.diff(rows[:, :5], axis=0)).max() < 1.5 * 1.5 / 100
    rig._play(np.r_[np.full(5, 0.5), 0.0, np.zeros(6)], None, start=rig.command.copy(),
              sides={'left'})
    big = np.asarray(rig.sent[-1]['points']['left'])
    assert len(big) >= int(100 * real_rig.MIN_MOVE_S)  # large moves keep the smooth ramp


def test_staged_t_is_pre_grasped_and_held_while_waiting():
    a = _assembly()
    a.pregrasp = True
    a._held_t = None
    t = SimpleNamespace(position_m=[0.15, 0.0, 0.0], head_center_m=[0.15, 0.0, 0.0])
    a.perceive = Mock(return_value=({'male': t}, {}))
    a.male_staged = Mock(return_value=True)
    a.close_look = Mock(return_value=(t, {}))
    a._head_pair = Mock(return_value={'center_m': [0.15, 0.0, 0.01], 'closing_axis': [1, 0, 0]})
    ctl._rotation, original = (lambda block: None), ctl._rotation
    try:
        a.right.grasp_lean.return_value = ('HELD', 0.5)
        outcome = a.prepare_male()
    finally:
        ctl._rotation = original
    assert outcome.success and a._held_t == 'HELD'
    a.right.carry_height.assert_called_once()
    assert outcome.steps[-1].startswith('T held')


def test_a_held_t_docks_as_soon_as_the_socket_is_ready_without_looking_for_it():
    a = _assembly()
    a._held_t = 'HELD'
    a._skip_first_check = True
    socket = SimpleNamespace(position_m=[0.005, -0.072, 0.0], yaw_rad=0.0,
                             quat_wxyz=[1.0, 0.0, 0.0, 0.0])
    a.perceive = Mock(return_value=({'female': socket}, {}))  # no T on the mat: it is held
    a.socket_ready = Mock(return_value=True)
    a.rim_covered = Mock(return_value=True)
    a.rig = SimpleNamespace(images=Mock(return_value={}))
    a.cameras, a.config = {}, {'mat_m': [0, 0, 0]}
    a.rough_socket, a.socket_pose, a.assembled_min_iou = True, (np.zeros(2), 0.0), 0.75
    checks = iter([{'assembled': True, 'iou_assembled': 0.78, 'iou_socket': 0.73}])
    ctl.assembly_check, original = (lambda *a, **k: next(checks)), ctl.assembly_check
    try:
        outcome = a.run_male()
    finally:
        ctl.assembly_check = original
    a.right.insert.assert_called_once()
    assert a.right.insert.call_args.args[0] == 'HELD'
    assert outcome.success and a._held_t is None


def test_v6_profile_restores_the_hardware_tested_pacing():
    """UI 'v6': the pacing and precise values of the 04:33Z run; v10 stays the default."""
    from omx_assembly.real_rig import DEFAULT_RUN_PROFILE, RUN_PROFILES
    assert DEFAULT_RUN_PROFILE == 'v10'
    v6, v10 = RUN_PROFILES['v6'], RUN_PROFILES['v10']
    assert (v6['settle_s'], v6['gripper_settle_s'], v6['short_ramp_s']) == (0.15, 0.2, None)
    assert (v6['precise_iterations'], v6['precise_tolerance_rad'], v6['precise_step_s']) == (4, 0.002, 0.3)
    assert not v6['pregrasp'] and not v6['reuse_perception']
    assert v10['pregrasp'] and v10['reuse_perception'] and v10['short_ramp_s'] == real_rig.SHORT_RAMP_S


def test_v6_profile_plays_small_moves_with_the_full_ramp():
    rig = object.__new__(real_rig.RealRig)
    rig.max_speed, rig.settle_s, rig.short_ramp_s = 1.0, 0.0, None
    rig.command = np.zeros(12)
    rig.command_lock = threading.Lock()
    rig.step_for = Mock()
    rig._check_envelope = Mock()
    rig._call = Mock(return_value={'stopped': None})
    goals = np.zeros(12)
    goals[0] = 0.01
    rig._play(goals, None, sides={'left'})
    points = rig._call.call_args.args[0]['points']['left']
    assert len(points) / real_rig.RATE_HZ >= real_rig.MIN_MOVE_S - 0.02


def test_reuse_off_makes_each_parallel_worker_look_again():
    assembly = object.__new__(Assembly)
    assembly.reuse_perception = False
    assembly.log = Mock()
    assembly._phase = threading.local()
    assembly.rig = SimpleNamespace()
    found = {'female': object(), 'male': object()}
    assembly.perceive = Mock(return_value=(found, {}))
    assembly.parallel_ready = Mock(return_value=(True, 'apart'))
    assembly.run_socket = Mock(return_value=Outcome(True))
    assembly.prepare_male = Mock(return_value=Outcome(True))
    assembly._last_perception = {'left': (found, {}, 0.0)}
    assembly._run_parallel_phase()
    assert getattr(assembly, '_reuse', {}) == {}
    assert not getattr(assembly, '_skip_first_check', False)
