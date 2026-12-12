"""Offline checks for assist.py (no ROS, no hardware)."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import assist as assist_module  # noqa: E402
from assist import CONFIG, HOLD_MAX_S, AssistLogic, forward_kinematics, quarter  # noqa: E402

DT = 0.01
ARM = [0.63, -0.23, 1.02, -0.20, 0.01]
AT_BOX, AWAY = (0.110, 0.209, 0.06), (0.176, 0.132, 0.04)


class Rig:
    """Arm follows exactly; the gripper moves at 0.84 rad/s and stops on an object."""

    def __init__(self, side='right', stop=-0.066, grip=0.6):
        self.xyz, self.stop, self.t = AWAY, stop, 100.0
        self.actual = ARM + [grip]
        self.logic = AssistLogic(side, lambda q: self.xyz)

    def run(self, grip, seconds, arm=ARM, stale=False):
        for _ in range(round(seconds / DT)):
            self.t += DT
            self.out = self.logic.step(list(arm) + [grip], None if stale else self.actual, self.t)
            step = 0.84 * DT
            target = max(self.out[5], self.stop)
            g = self.actual[5]
            self.actual = list(self.out[:5]) + [g + max(-step, min(step, target - g))]
        return self.out


def grasped(**kw):
    rig = Rig(stop=0.05, **kw)
    rig.run(0.6, 0.5)
    rig.run(-0.15, 0.5)
    rig.run(0.35, 2.0)     # the real failure: policy reopens after 0.5 s
    return rig


def test_policy_passes_unchanged_without_a_grasp():
    rig = Rig()
    assert rig.run(0.5, 1.0) == ARM + [0.5]
    assert rig.logic.mode == 'PASS'


def test_grasp_survives_early_reopen():
    rig = grasped()
    assert rig.logic.mode == 'HOLD' and rig.out[5] == CONFIG['right']['hold_cmd']
    moved = [v + 0.1 for v in ARM]
    assert rig.run(0.4, 5.0, arm=moved)[:5] == moved     # the arm still follows the policy
    assert rig.logic.mode == 'HOLD'


def test_arm_is_still_while_closing():
    rig = Rig(stop=0.05)
    rig.run(0.6, 0.5)
    assert rig.run(-0.15, 0.3, arm=[v + 0.2 for v in ARM])[:5] == [v + 0.2 for v in ARM]
    assert rig.run(-0.15, 0.1)[:5] == [v + 0.2 for v in ARM]
    assert rig.logic.mode == 'CLOSING'


def test_release_only_in_zone_and_only_when_sustained():
    rig = grasped()
    rig.xyz = AT_BOX
    rig.run(-0.1, 1.0)
    assert rig.logic.mode == 'HOLD'
    rig.run(0.5, 0.1)
    assert rig.logic.mode == 'HOLD'
    assert rig.run(0.5, 0.4)[5] == 0.5
    assert rig.logic.mode == 'PASS'


def test_hold_ends_at_time_limit():
    rig = grasped()
    rig.run(0.5, HOLD_MAX_S)
    assert rig.logic.mode == 'PASS' and rig.logic.reason == 'hold time limit'


def test_empty_close_returns_to_policy_and_needs_reopen():
    rig = Rig()
    rig.run(0.6, 0.5)
    rig.run(-0.15, 2.0)
    assert rig.logic.misses == 1 and rig.logic.mode == 'PASS'
    rig.run(-0.15, 3.0)
    assert rig.logic.misses == 1


def test_lost_object_is_noticed():
    rig = grasped()
    rig.stop = -0.066
    rig.run(0.5, 1.0)
    assert rig.logic.lost == 1 and rig.logic.mode == 'PASS'


def test_retry_is_slow_and_ends_at_start():
    rig = Rig()
    rig.run(0.5, 0.5)
    assert rig.logic.command('retry', rig.t) == (True, 'RETRY')
    previous, begin, goal = rig.out, list(rig.out), CONFIG['right']['start']
    for _ in range(1400):
        out = rig.run(0.0, DT)
        if rig.logic.mode != 'RETRY':
            break
        assert max(abs(a - b) for a, b in zip(out[:5], previous[:5])) <= 0.3 * DT + 1e-9
        done = [(o - b) / (g - b) for o, b, g in zip(out[:5], begin, goal) if abs(g - b) > 0.05]
        assert max(done) - min(done) < 1e-6               # joints stay on one straight line
        previous = out
    assert rig.logic.reason == 'retry: at start pose'


def test_command_rules():
    rig = grasped()
    assert not rig.logic.command('retry', rig.t)[0]      # never drop a part by retrying
    assert rig.logic.command('release', rig.t)[0]
    assert not rig.logic.command('release', rig.t)[0]
    assert not rig.logic.command('fly', rig.t)[0]


@pytest.mark.parametrize('how', ['pause', 'stale'])
def test_pause_or_stale_state_resets(how):
    rig = grasped()
    if how == 'pause':
        rig.t += 2.0
    rig.run(0.5, 0.05, stale=how == 'stale')
    assert rig.logic.mode == 'PASS' and math.isclose(rig.out[5], 0.5)


@pytest.mark.parametrize('stop, mode', [(0.077, 'PASS'), (0.084, 'PASS'), (0.095, 'HOLD'), (0.163, 'HOLD')])
def test_left_empty_close_is_not_held(stop, mode):
    rig = Rig('left', stop=stop)
    rig.run(0.5, 0.5)
    rig.run(0.0, 1.5)
    assert rig.logic.mode == mode


def planar_tip(q):
    """Small stand-in arm: j1 turns the base, j2/j3 are two 0.16 m links, j4 the hand."""
    a, b, c = q[1], q[1] + q[2], q[1] + q[2] + q[3]
    r = 0.12 * math.sin(a) + 0.16 * math.cos(b) + 0.12 * math.cos(c)
    z = 0.097 + 0.12 * math.cos(a) - 0.16 * math.sin(b) - 0.12 * math.sin(c)
    return r * math.cos(q[0]), r * math.sin(q[0]), z


class RealRig(Rig):
    def __init__(self, side='right', stop=0.05, **kw):
        super().__init__(side, stop=stop, **kw)
        self.logic = AssistLogic(side, planar_tip)

    def at(self, xyz):
        from assist import move_tip
        q = list(ARM)
        for i in range(1, 41):
            here = planar_tip(q)
            q = move_tip(planar_tip, q, [h + (g - h) / (41 - i) for h, g in zip(here, xyz)])
        self.actual[:5] = q
        return q


def test_high_close_is_lowered_then_held():
    rig = RealRig()
    x, y, _ = planar_tip(ARM)
    arm = rig.at((x, y, 0.065))
    rig.run(0.6, 0.5, arm=arm)
    low = 1.0
    for _ in range(400):
        rig.run(-0.15, DT, arm=arm)
        low = min(low, planar_tip(rig.actual)[2])
        if rig.logic.mode == 'HOLD':
            break
    assert rig.logic.mode == 'HOLD' and rig.logic.aligns == 1
    assert CONFIG['right']['grasp_z'] - 0.001 <= low <= CONFIG['right']['grasp_z'] + 0.001
    assert math.dist(planar_tip(rig.actual)[:2], (x, y)) < 0.01


@pytest.mark.parametrize('offset, used', [(0.02, 1), (0.06, 0)])
def test_aim_corrects_small_errors_only(offset, used):
    rig = RealRig()
    x, y, _ = planar_tip(ARM)
    arm = rig.at((x, y, 0.040))
    assert rig.logic.command(f'aim {x:.4f} {y + offset:.4f}', rig.t)[0]
    rig.run(0.6, 0.5, arm=arm)
    rig.run(-0.15, 3.0, arm=arm)
    assert sum(why.startswith('close:') for _, _, why in rig.logic.events) == used


def test_bad_aim_is_refused():
    rig = Rig()
    for bad in ('aim', 'aim 1', 'aim nan 0.1', 'aim 2 2', 'aim 0 0', 'aim a b'):
        assert not rig.logic.command(bad, rig.t)[0]


def test_align_moves_slowly_and_stops_on_pause():
    rig = RealRig()
    x, y, _ = planar_tip(ARM)
    arm = rig.at((x, y, 0.065))
    rig.run(0.6, 0.5, arm=arm)
    previous = rig.out
    for _ in range(40):
        out = rig.run(-0.15, DT, arm=arm)
        assert max(abs(a - b) for a, b in zip(out[:5], previous[:5])) <= 0.3 * DT + 1e-9
        previous = out
    assert rig.logic.mode == 'ALIGN'
    rig.t += 2.0
    assert rig.run(0.5, DT, arm=arm) == arm + [0.5]
    assert rig.logic.mode == 'PASS'


def carried():
    """Grasp with the stand-in arm, then let assist.py carry the object to the goal."""
    rig = RealRig()
    rig.logic.cfg = {**rig.logic.cfg, 'lift_z': 0.09, 'retreat': 0,
                     'approach': [(0, 0, 0.09, list(ARM)), (0, 0, 0.06, list(ARM))]}
    x, y, _ = planar_tip(ARM)
    rig.logic.place = (x - 0.02, y + 0.03)
    arm = rig.at((x, y, 0.040))
    rig.run(0.6, 0.5, arm=arm)
    rig.run(-0.15, 0.5, arm=arm)
    while rig.logic.mode != 'HOLD':
        rig.run(-0.15, DT, arm=arm)
    return rig, arm


def test_after_a_grasp_the_arm_waits_then_lifts_slowly():
    rig, arm = carried()
    start = planar_tip(rig.actual)
    jerk = [v + 0.2 for v in arm]                 # what the policy did in act4_Test
    rig.run(0.5, 0.5, arm=jerk)
    assert math.dist(planar_tip(rig.actual), start) < 0.001
    previous = planar_tip(rig.actual)
    while planar_tip(rig.actual)[2] < 0.085:
        rig.run(0.5, DT, arm=jerk)
        here = planar_tip(rig.actual)
        assert math.dist(here, previous) / DT < 0.06                  # m/s
        assert math.dist(here[:2], start[:2]) < 0.004                 # straight up
        previous = here


def test_object_is_released_at_the_place_point():
    rig, arm = carried()
    opened = None
    for _ in range(4000):
        rig.run(0.5, DT, arm=arm)
        if opened is None and rig.logic.mode == 'ALIGN' and rig.out[5] > 0.2:
            opened = planar_tip(rig.actual)
        if rig.logic.mode == 'PASS':
            break
    assert math.dist(opened, (*rig.logic.place, 0.06)) < 0.006
    assert rig.logic.released == 1


def wrist(q):
    return q[4] - q[0]


@pytest.mark.parametrize('off', [0.6, -0.6, 0.0, math.pi / 2 + 0.05])
def test_wrist_turns_to_the_box_faces_above_the_box(off):
    rig = Rig()
    rig.logic.tip = planar_tip
    rig.logic.cfg = {**rig.logic.cfg, 'grasp_pitch': None, 'take_over_z': None}     # as the left hand
    rig.run(0.5, 0.3)
    x, y, _ = planar_tip(rig.actual)
    start = wrist(rig.actual)
    assert rig.logic.command(f'aim {x:.4f} {y:.4f} {start + off:.4f}', rig.t)[0]
    want = quarter(off)
    for _ in range(1600):
        rig.run(0.0, DT)
        moving = 0.1 < abs(wrist(rig.actual) - start) < abs(want) - 0.1
        assert not moving or planar_tip(rig.actual)[2] > 0.07
        if rig.logic.mode == 'CLOSING':
            break
    assert rig.logic.mode == 'CLOSING'
    assert abs(quarter(wrist(rig.actual) - start - off)) < 0.13


def test_place_turn_is_added_and_limited():
    rig, arm = carried()
    assert not rig.logic.command('place 0.2 0.1 1.0', rig.t)[0]
    assert not rig.logic.command('place 0.2 0.1 nan', rig.t)[0]
    x, y = rig.logic.cfg['release_xy']
    assert rig.logic.command(f'place {x} {y} -0.5', rig.t)[0]
    assert rig.logic.turn == -0.5
    rig, arm = carried()
    rig.logic.turn = -0.5
    for _ in range(4000):
        rig.run(0.5, DT, arm=arm)
        if rig.logic.mode == 'ALIGN' and rig.logic.grip > 0.2:
            break
    assert abs(rig.actual[4] - (rig.logic.cfg['approach'][-1][3][4] - 0.5)) < 0.02


def test_jobs_need_a_folded_arm_and_sane_numbers():
    rig = RealRig()
    rig.run(0.5, 0.1)
    assert not rig.logic.command('pick 0.2 0.1 0.3', rig.t)[0]               # the arm is out
    rig.logic.tip = lambda q: (0.06, 0.0, 0.04)
    for bad in ('pick', 'pick 1 2', 'pick 0.2 nan 0', 'move 0.2 0.1 0', 'move 0.2 0.1 0 0.2 0.1 2.5', 'picking 0 0 0'):
        assert not rig.logic.command(bad, rig.t)[0]
    assert rig.logic.jobs == 0 and rig.logic.mode == 'PASS'


URDF_ARM = '<robot name="r">' + ''.join(
    f'<joint name="{n}" type="{k}"><parent link="{p}"/><child link="{c}"/><origin xyz="{o}"/><axis xyz="{a}"/></joint>'
    for n, k, p, c, o, a in (
        ('joint1', 'revolute', 'b', '1', '0 0 0.06', '0 0 1'), ('joint2', 'revolute', '1', '2', '0 0 0.04', '0 1 0'),
        ('joint3', 'revolute', '2', '3', '0.04 0 0.11', '0 1 0'), ('joint4', 'revolute', '3', '4', '0.16 0 0', '0 1 0'),
        ('joint5', 'revolute', '4', '5', '0.03 0 0', '1 0 0'),
        ('tip', 'fixed', '5', 'end_effector_link', '0.10 0 0', '1 0 0'))) + '</robot>'


@pytest.mark.parametrize('turn', [math.pi / 2, -0.7])
def test_move_takes_turns_and_lays_down_then_returns_to_the_policy(turn):
    rig = Rig(stop=0.05, grip=0.69)
    tip = rig.logic.tip = forward_kinematics(URDF_ARM)
    home = CONFIG['right']['start'][:5]
    rig.actual[:5] = home
    rig.run(0.69, 0.1, arm=home)
    assert math.hypot(*tip(home)[:2]) < 0.12
    ok, why = rig.logic.command(f'move 0.15 0.08 0.4 0.18 0.13 {turn:.4f}', rig.t)
    assert ok, why
    take = put = None
    for _ in range(6000):
        previous = list(rig.actual[:5])
        rig.run(0.69, DT, arm=home)
        if rig.logic.mode == 'PASS':
            break
        assert max(abs(a - b) for a, b in zip(rig.actual[:5], previous)) < 0.35 * DT + 1e-6
        if rig.logic.mode == 'CLOSING' and not take:
            take = tip(rig.actual[:5]), wrist(rig.actual)
        if rig.logic.then == 'open' and rig.logic.grip > 0.2 and not put:
            put = tip(rig.actual[:5]), wrist(rig.actual)
    assert rig.logic.moved == 1 and rig.logic.released == 0 and rig.logic.job is None
    assert math.dist(take[0], (0.15, 0.08, 0.027)) < 0.006 and math.dist(put[0], (0.18, 0.13, 0.030)) < 0.006
    assert abs(put[1] - take[1] - turn) < 0.01


def test_failed_pick_gives_the_arm_back():
    rig = Rig(stop=-0.066, grip=0.69)                         # nothing between the fingers
    rig.logic.tip = forward_kinematics(URDF_ARM)
    home = CONFIG['right']['start'][:5]
    rig.actual[:5] = home
    rig.run(0.69, 0.1, arm=home)
    assert rig.logic.command('pick 0.15 0.08 0.4', rig.t)[0]
    rig.run(0.69, 20.0, arm=home)
    assert rig.logic.misses == 1 and rig.logic.job is None and rig.out == home + [0.69]


def test_planning_is_fast_enough_for_the_stale_check():
    import time
    tip = forward_kinematics(URDF_ARM)
    home = CONFIG['right']['start']
    for x, y in ((0.22, 0.17), (0.15, 0.05), (0.40, 0.00)):
        logic = AssistLogic('right', tip)
        logic.step(home, home, 1.0)
        start = time.perf_counter()
        logic.command(f'move {x} {y} 0.4 0.18 0.13 1.0', 1.0)
        assert time.perf_counter() - start < assist_module.STATE_STALE_S / 2


def near_t(side_m, height=0.06):
    """Right hand near an aimed T, real link lengths; the policy never asks to close."""
    rig = Rig(stop=0.05)
    tip = rig.logic.tip = forward_kinematics(URDF_ARM)
    pose = assist_module.move_tip(tip, ARM, (0.175, 0.128, height), 9.0)
    rig.actual[:5] = pose
    assert rig.logic.command(f'aim 0.175 {0.128 + side_m:.4f}', rig.t)[0]
    return rig, tip, pose


def test_t_is_taken_over_before_the_policy_hand_pushes_it():
    rig, tip, pose = near_t(0.03)
    for _ in range(1500):
        rig.run(0.6, DT, arm=pose)
        x, y, z = tip(rig.actual[:5])
        assert math.dist((x, y), (0.175, 0.158)) < 0.006 or z > 0.055       # down only over the T
        if rig.logic.mode == 'CLOSING':
            break
    assert rig.logic.mode == 'CLOSING'
    assert math.dist(tip(rig.actual[:5]), (0.175, 0.158, CONFIG['right']['grasp_z'])) < 0.006
    assert abs(sum(rig.actual[1:4]) - CONFIG['right']['grasp_pitch']) < 0.02


def test_t_is_not_taken_by_a_wrong_side():
    rig, _, pose = near_t(0.05)                               # rand4_Test: closed 4.6 cm away
    rig.run(0.6, 0.5, arm=pose)
    assert rig.run(-0.15, 3.0, arm=pose)[5] >= CONFIG['right']['open_rad']
    assert rig.logic.misses == 1 and rig.logic.holds == 0
    rig.logic.command('aim 0.175 0.128', rig.t)              # looked again: free to grasp
    rig.run(0.6, 0.5, arm=pose)
    assert rig.logic.mode == 'ALIGN'


def test_policy_gets_no_turn_between_letting_go_and_folding():
    rig, arm = carried()
    modes = []
    for _ in range(6000):
        rig.run(0.5, DT, arm=[v - 0.5 for v in arm])
        modes.append(rig.logic.mode)
        if rig.logic.released and modes[-1] == 'PASS':
            break
    kept = [m for i, m in enumerate(modes) if not i or m != modes[i - 1]]
    assert kept[-3:] == ['ALIGN', 'RETRY', 'PASS'] and rig.logic.released == 1


def test_fold_starts_from_the_arm_not_from_a_far_policy_command():
    rig = Rig()
    rig.run(0.6, 0.1)
    here = list(rig.actual[:5])
    rig.logic.last_out = [v + 0.4 for v in here] + [0.6]
    assert rig.logic.command('retry', rig.t)[0]
    assert max(abs(a - b) for a, b in zip(rig.run(0.6, DT)[:5], here)) < 0.01


def test_parked_arm_stays_folded_whatever_the_policy_says():
    rig = Rig()
    rig.run(0.6, 0.5)
    home = CONFIG['right']['start']
    assert rig.logic.command('park', rig.t)[0]
    rig.run(0.6, 12.0)
    assert rig.logic.mode == 'PARK'
    for policy_grip in (0.6, -0.15, 0.6):
        assert rig.run(policy_grip, 1.0) == home
    assert rig.run(0.6, 1.0, stale=True) == home and rig.logic.mode == 'PARK'
    assert rig.logic.holds == rig.logic.misses == 0
    assert rig.logic.command('unpark', rig.t)[0] and rig.run(0.5, DT) == ARM + [0.5]


def test_park_is_refused_with_a_part_in_the_hand_and_ends_on_a_pause():
    assert not grasped().logic.command('park', 103.0)[0]
    rig = Rig()
    rig.run(0.6, 0.1)
    rig.logic.command('park', rig.t)
    rig.run(0.6, 12.0)
    rig.t += 2.0
    assert rig.run(0.5, DT) == ARM + [0.5]


def test_policy_shaking_is_calmed_on_the_way_to_an_aimed_part():
    rig = Rig()
    rig.logic.command('aim 0.20 0.20', rig.t)                 # far from the stand-in hand
    rig.run(0.6, 1.0)
    out = []
    for i in range(300):
        shaken = ARM[0] + 0.02 * math.sin(2 * math.pi * 4 * i * DT)
        out.append(rig.run(0.6, DT, arm=[shaken] + ARM[1:])[0])
    assert max(out[100:]) - min(out[100:]) < 0.3 * 0.04
    assert abs(rig.run(0.6, 2.0, arm=[v + 0.3 for v in ARM])[0] - ARM[0] - 0.3) < 1e-3      # still gets there
