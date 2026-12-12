"""Offline checks for assist.py (no ROS, no hardware)."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from assist import CONFIG, HOLD_MAX_S, AssistLogic, quarter  # noqa: E402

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
    rig.logic.cfg = {**rig.logic.cfg, 'grasp_pitch': None}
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
