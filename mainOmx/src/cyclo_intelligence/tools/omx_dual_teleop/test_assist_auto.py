"""Offline checks for assist_auto.py decisions (no ROS, no camera)."""
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from assist_auto import GOAL_PX, MAX_RETRIES, AutoPlan, hand_xy, place_xy  # noqa: E402

T, BOX, GOAL = (219, 327), (465, 377), (322, 258)


def arm(**kw):
    return {'mode': 'PASS', 'misses': 0, 'lost': 0, 'released': 0, 'retries': 0,
            'tip_xyz_m': [0.2, 0.1, 0.04], **kw}


class World:
    def __init__(self, parts=(T, BOX)):
        self.plan, self.t, self.parts = AutoPlan(), 0.0, list(parts)
        self.status = {'left': arm(), 'right': arm()}

    def step(self, dt=0.2, parts=True, hole=True):
        self.t += dt
        return self.plan.step(self.t, self.status, self.parts if parts else None, hole)

    def kinds(self, actions):
        return [a[0] for a in actions if a[0] != 'say']

    def fold(self, side):
        self.status[side].update(mode='PASS', tip_xyz_m=[0.2, 0.1, 0.04])
        for _ in range(20):
            if ('retry', side) in self.step(parts=False):
                break
        else:
            raise AssertionError('no fold requested')
        self.status[side]['retries'] += 1
        self.status[side]['mode'] = 'RETRY'
        assert self.step() == []                 # never judge while the arm moves
        self.status[side]['tip_xyz_m'] = [0.07, 0.0, 0.04]   # folded, still in RETRY


def test_whole_task():
    w = World()
    assert ('instruct', 'left_U') in w.step()
    w.status['left']['released'] = 1
    w.step(parts=False)
    w.fold('left')
    w.parts = [T, GOAL]
    actions = w.step()
    assert ('instruct', 'right_T') in actions
    aim = next(a for a in actions if a[0] == 'aim')
    assert aim[1] == 'right' and math.dist(aim[2:], (0.175, 0.132)) < 0.01   # demo grasp for this T
    w.status['right']['released'] = 1
    w.step(parts=False)
    w.fold('right')
    w.parts = [GOAL]
    assert w.kinds(w.step(hole=False)) == ['pause'] and w.plan.result.startswith('done')
    assert w.step() == []


def test_missing_t_with_an_open_box_is_not_done():
    w = World((T, GOAL))
    w.step()
    w.status['right']['misses'] = 3
    w.fold('right')
    w.parts = [GOAL]                                         # act3_Test: a hand covered the T
    w.step(hole=True)
    assert not w.plan.result.startswith('done')


def test_box_already_at_goal_starts_with_right():
    assert ('instruct', 'right_T') in World((T, GOAL)).step()


def test_box_not_at_goal_is_tried_again_without_switching():
    w = World()
    w.step()
    w.status['left']['released'] = 1
    w.step(parts=False)
    w.fold('left')
    w.parts = [T, (400, 300)]
    actions = w.step()
    assert w.kinds(actions) == ['aim'] and w.plan.side == 'left'


def test_place_follows_the_box():
    assert math.dist(place_xy(GOAL_PX), (0.108, 0.210)) < 1e-9
    x, y = place_xy((339, 272))
    assert 0.003 < x - 0.108 < 0.007 and 0.017 < y - 0.210 < 0.022


def test_misses_fold_then_give_up():
    w = World((T, GOAL))
    w.step()
    for i in range(MAX_RETRIES + 1):
        w.status['right']['misses'] += 3
        w.fold('right')
        actions = w.step()
    assert w.kinds(actions) == ['pause'] and 'gave up' in w.plan.result


def test_wrong_number_of_parts_never_moves():
    assert World((T,)).step()[0] == ('pause',)
    w = World()
    assert w.step(parts=False) == []


def test_blocked_view_folds_again():
    w = World()
    w.step()
    w.status['left']['misses'] = 3
    assert ('retry', 'left') in w.step()
    w.status['left'].update(retries=1, mode='PASS')          # came out again before the check
    w.parts = [T]                                            # the arm hides the box
    assert ('retry', 'left') in w.step(dt=1.2)
    assert not w.plan.result


def test_time_limit():
    w = World()
    w.step()
    assert w.kinds(w.step(dt=1000)) == ['pause']


def test_left_map_matches_demo_grasp():
    assert math.dist(hand_xy('left', (453, 382)), (0.214, -0.098)) < 0.01
    assert GOAL_PX == (316, 264)


def test_fallen_box_stops_the_run():
    w = World()
    w.step()
    w.status['left']['released'] = 1
    w.step(parts=False)
    w.fold('left')
    w.parts = [T, GOAL]
    assert w.kinds(w.step(hole=False)) == ['pause'] and 'fell over' in w.plan.result
