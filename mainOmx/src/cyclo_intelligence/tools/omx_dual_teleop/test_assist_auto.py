"""Offline checks for assist_auto.py decisions (no ROS, no camera)."""
import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from assist_auto import (GOAL_PX, MAX_RETRIES, MOUTH_PX, MOUTH_RAD, AutoPlan, hand_xy, lie, opening, place_xy,  # noqa: E402
                         white_area)  # noqa: E402

T, BOX, GOAL = (219, 327), (465, 377), (322, 258)


def arm(**kw):
    return {'mode': 'PASS', 'misses': 0, 'lost': 0, 'released': 0, 'retries': 0, 'jobs': 0, 'moved': 0,
            'tip_xyz_m': [0.07, 0.0, 0.04], **kw}              # folded, as both arms are at the start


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
    w.status['left'].update(retries=1, mode='PASS', tip_xyz_m=[0.2, 0.1, 0.04])      # came out again before the check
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


def test_t_on_top_of_the_box_is_not_done():
    w = World((T, GOAL))
    w.step()
    w.status['right']['released'] = 1
    w.step(parts=False)
    w.fold('right')
    w.t += 0.2
    w.parts = [GOAL]
    assert w.plan.step(w.t, w.status, w.parts, False, None, 1840)[0] == ('pause',)     # act9_Test
    assert 'not in it' in w.plan.result


def test_turned_box_turns_the_hand():
    w = World((T, GOAL))
    actions = w.plan.step(0.1, w.status, w.parts, True, (MOUTH_PX, MOUTH_RAD - 0.6))
    place = next(a for a in actions if a[0] == 'place')
    assert math.dist(place[2:4], (0.108, 0.210)) < 1e-9 and abs(place[4] + 0.6) < 1e-9
    w = World()
    actions = w.plan.step(0.1, w.status, w.parts, True, (BOX, 0.37))
    assert len(next(a for a in actions if a[0] == 'aim')) == 5


def test_opening_angle_and_area_on_a_drawn_box():
    cv2, np = pytest.importorskip('cv2'), pytest.importorskip('numpy')
    for deg in (0, 20, 45, 70):
        view = np.full((480, 640, 3), (120, 130, 40), 'uint8')
        for size, colour, line in ((36, (250, 250, 250), -1), (23, (40, 40, 40), 2)):
            corners = cv2.boxPoints(((318.0, 260.0), (size, size), deg)).astype('int32')
            cv2.drawContours(view, [corners], 0, colour, line)
        centre, angle = opening(view, (319, 261))
        assert math.dist(centre, (318, 260)) < 1.0
        assert abs((math.degrees(angle) - deg + 45) % 90 - 45) < 3
        assert 1200 < white_area(view, (319, 261)) < 1500
    assert opening(np.full((480, 640, 3), 250, 'uint8'), (319, 261)) is None


def test_hand_over_the_table_stops_the_run():
    w = World((T, GOAL))
    assert w.plan.step(0.1, w.status, None, hand=True) == []       # nothing moves yet
    assert w.plan.step(0.3, w.status, None, hand=True) == []
    w.step()
    assert w.plan.step(1.0, w.status, None, hand=True) == []       # one look may be wrong
    assert w.plan.step(1.2, w.status, None, hand=True)[0] == ('pause',)
    assert 'hand' in w.plan.result and w.step() == []


def look(w, lying=None, **kw):
    w.t += 0.2
    return w.plan.step(w.t, w.status, w.parts, kw.pop('hole', True), lying=lying, **kw)


def test_t_anywhere_is_first_brought_to_its_place():
    w = World(((150, 300), BOX))
    actions = look(w, math.radians(200))
    assert w.kinds(actions) == ['instruct'] and ('instruct', 'right_T') in actions
    job = look(w)[0]
    assert job[:2] == ('move', 'right') and abs(abs(job[7]) - math.pi / 2) < 1e-9    # a quarter at a time
    w.status['right'].update(jobs=1, mode='ALIGN')
    assert look(w) == []
    w.status['right'].update(moved=1, mode='PASS')
    look(w)
    w.fold('right')
    w.parts = [(220, 330), BOX]
    look(w, math.radians(200 - 90))                          # still turned: again
    assert look(w)[0][0] == 'move'
    w.status['right'].update(jobs=2, moved=2, mode='PASS')
    look(w)
    w.fold('right')
    assert ('instruct', 'left_U') in look(w, math.radians(60))


def test_box_in_the_way_of_the_t_goes_first():
    assert ('instruct', 'left_U') in look(World(((100, 350), (240, 300))), 1.0)
    w = World(((330, 260), (240, 300)))
    assert ('pause',) in look(w, 1.0)


def test_unreadable_t_is_not_touched():
    w = World(((100, 350), BOX))
    assert ('pause',) in look(w, None) and 'how the T lies' in w.plan.result


def test_refused_job_stops_after_two_tries():
    w = World(((100, 350), BOX))
    look(w, 1.0)
    for _ in range(40):
        look(w, 1.0)
    w.status['right'].update(retries=1, tip_xyz_m=[0.07, 0.0, 0.04])
    for _ in range(40):
        look(w, 1.0)
    assert 'refused' in w.plan.result


def test_missed_box_is_taken_from_above():
    w = World()
    w.step()
    w.status['left']['misses'] = 3
    w.fold('left')
    look(w, mouth=(BOX, 0.5))
    assert look(w)[0][:2] == ('pick', 'left')


def test_t_direction_on_drawn_pictures():
    cv2, np = pytest.importorskip('cv2'), pytest.importorskip('numpy')
    for deg in range(0, 360, 35):
        view = np.full((480, 640, 3), (120, 130, 40), 'uint8')
        f = np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])
        s = np.array([-f[1], f[0]])
        for low, high, half in ((-8, 8, 17), (7, 27, 8.5)):
            corners = [np.array([200, 300]) + a * f + b * s for a, b in ((low, -half), (high, -half), (high, half), (low, half))]
            cv2.fillPoly(view, [np.round(corners).astype('int32')], (250, 250, 250))
        angle, _ = lie(view, np.array([200, 300]) + 7 * f)
        assert abs((math.degrees(angle) - deg + 180) % 360 - 180) < 6
    box = np.full((480, 640, 3), (120, 130, 40), 'uint8')
    cv2.rectangle(box, (182, 282), (218, 318), (250, 250, 250), -1)
    assert lie(box, (200, 300)) is None


def test_right_looks_again_after_one_miss_or_a_long_wait():
    w = World((T, GOAL))
    w.step()
    w.status['right']['misses'] = 1
    assert ('retry', 'right') in w.step()
    w = World((T, GOAL))
    w.step()
    w.step()
    assert ('retry', 'right') in w.step(dt=61)


def test_fold_made_by_the_assistant_is_followed_by_the_check():
    w = World((T, GOAL))
    w.step()
    w.status['right'].update(released=1, mode='RETRY')
    w.step(parts=False)
    assert w.kinds(w.step(parts=False)) == []                # it folds already: no second request
    w.status['right'].update(mode='PASS', tip_xyz_m=[0.07, 0.0, 0.04])
    w.parts = [GOAL]
    w.step(hole=False)
    assert w.plan.result.startswith('done')


def test_idle_arm_is_parked_and_the_working_one_is_free():
    w = World((T, GOAL))
    assert w.plan.idle(w.status) == []
    w.step()
    w.status['right']['parked'] = True
    assert w.plan.idle(w.status) == [('unpark', 'right'), ('park', 'left')]
    w.status['right']['parked'], w.status['left']['parked'] = False, True
    assert w.plan.idle(w.status) == []


def test_both_arms_out_stops_the_run():
    w = World((T, GOAL))
    w.step()
    w.status['right']['tip_xyz_m'] = [0.145, 0.109, 0.074]
    assert w.step() == []
    w.status['left']['tip_xyz_m'] = [0.13, -0.14, 0.09]
    assert w.step()[0] == ('pause',) and 'both arms' in w.plan.result


def test_box_set_down_turned_is_taken_again_twice_at_most():
    w = World()
    w.step()
    crooked = (GOAL, MOUTH_RAD - math.radians(23))
    for i in range(3):
        w.status['left']['released'] += 1
        look(w)
        w.fold('left')
        w.parts = [T, GOAL]
        actions = look(w, mouth=crooked)
        assert ('instruct', 'left_U' if i < 2 else 'right_T') in actions
        if i < 2:
            assert look(w, mouth=crooked)[0][:2] == ('pick', 'left')
            w.status['left']['jobs'] += 1


def test_small_turn_of_the_t_is_corrected_once_not_forever():
    off = math.radians(62 + 10)                               # rand7_Test: 71-76 deg after every move
    w = World((T, BOX))
    assert ('instruct', 'right_T') in look(w, off)
    assert look(w, off)[0][0] == 'move'
    w.status['right'].update(jobs=1, moved=1)
    look(w, off)
    w.fold('right')
    assert ('instruct', 'left_U') in look(w, off)
    assert not w.plan._t_ok((250, 330))                      # the place still has to be right
    w.plan.lying = math.radians(62 + 20)
    assert not w.plan._t_ok(T)
