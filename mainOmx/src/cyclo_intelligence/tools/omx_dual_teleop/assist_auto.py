#!/usr/bin/env python3
"""Runs the two-arm task with the grasp assistant; started by `assist_ctl.py auto`.

Waits for the operator's Start, then: left_U -> camera check -> right_T -> camera
check -> pause the policy. It never starts the inference. It looks at camera3 only
while the arm in use is folded, and tells assist.py where the part is (aim).

Pixel maps: least squares fit of the demo hand position when the gripper touched the
part against the part position in camera3 (640x480); median residual 0.5 cm. They hold only for
this camera mounting. UNVERIFIED on the robot. No hand or collision detection.
"""
import math

GOAL_PX = (316, 264)                 # box centre in the right_T demos
GOAL_OK_PX = 45                      # about 3 cm
PIXEL_TO_XY = {'left': ((-4.9e-05, 0.000803, -0.062615), (0.000800, 0.000116, -0.506569)),
               'right': ((-7.9e-05, 0.000832, -0.078388), (0.000873, 3.7e-05, -0.070461))}
# A missed T is usually pushed away and turned: look again at once (rand4_Test).
MISSES_BEFORE_RETRY, MAX_RETRIES = {'left': 3, 'right': 1}, 4
WORK_MAX_S = 60.0                    # longest wait for a grasp in the good runs: 27 s
BACK_OFF_S = 0.2                     # assist.py lifts the hand itself after releasing
HOLE_DARK_PX = 25
FOLDED_M = 0.085                     # hand this close to its base: out of the camera's way
TIME_LIMIT_S = 420.0


RELEASE_XY = {'right': (0.108, 0.210)}   # demo release point for a box exactly at GOAL_PX
# The box opening in camera3 at the start of 53 right_T demos: centre and angle (clockwise,
# modulo a quarter turn; spread 2 px and 3 deg).
MOUTH_PX, MOUTH_RAD = (315.7, 260.5), math.radians(38.3)
# Opening angle minus wrist direction (joint5 - joint1) when the left hand closes along the
# box faces: median of 34 demos 18.7 deg, act7_Test and act11_Test 18-23 deg.
GRIP_OFFSET_RAD = math.radians(19.5)
# White area at the goal: box with the T in it 1240-1530 px, with the T stuck on top 1840-1890.
INSERTED_MAX_PX = 1680
# Where the T must lie, and how, before the policy takes it for the insertion (demos and
# act7_Test). Anywhere else it is first brought here from above, as the demos did.
T_PX, T_RAD, T_OK_PX, T_OK_RAD = (219, 329), math.radians(62), 14, math.radians(7)
# A T on its narrow side (gripped at 0.038 instead of 0.062 rad) is seen 8-14 deg off however often
# it is laid down again, and still went in (rand7_Test): after one small correction this will do.
T_LAID_RAD = math.radians(15)
T_GRIP_M = -0.003                    # vertical grasps met the T this far from its centre, along the stem
CROWDED_PX = 75
# Opening 2-5 deg off went in (rand2, rand3), 23 deg off did not, even with the T turned (rand6_Test).
MOUTH_OK_RAD, MAX_STRAIGHTEN = math.radians(10), 2
JOB_WAIT_S = 2.0
OUT_M = 0.13                         # both hands this far out never happened in a good run
MAX_MOVES = 5


def quarter(angle):
    return (angle + math.pi / 4) % (math.pi / 2) - math.pi / 4


def place_xy(box, mouth=None):
    """Where the right hand lets the T go: the demo point moved by the offset of the opening
    (or, when that cannot be measured, of the whole box)."""
    here, goal = hand_xy('right', mouth[0] if mouth else box), hand_xy('right', MOUTH_PX if mouth else GOAL_PX)
    return tuple(r + h - g for r, h, g in zip(RELEASE_XY['right'], here, goal))


def hand_xy(side, px):
    return tuple(a * px[0] + b * px[1] + c for a, b, c in PIXEL_TO_XY[side])


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def t_grip(px, lying):
    """Hand position over a T at px whose stem points to lying (rad, clockwise from image right)."""
    x, y = hand_xy('right', px)
    return x + T_GRIP_M * math.sin(lying), y + T_GRIP_M * math.cos(lying)


class AutoPlan:
    """Decisions only. step() returns (action, argument...) tuples to carry out."""

    def __init__(self):
        self.side, self.state, self.retries = None, 'start', 0
        self.result = None
        self.hands = self.moves = self.straightened = 0
        self.lying = None
        self.refused = 0
        self.corrected = False               # the last move was already a small correction

    def _finish(self, text):
        self.result = text
        return [('pause',), ('say', text)]

    def _t_ok(self, part):
        return math.dist(part, T_PX) <= T_OK_PX and (
            self.lying is None or abs(wrap(self.lying - T_RAD)) <= (T_LAID_RAD if self.corrected else T_OK_RAD))

    def _next(self, parts, status):
        """What to do with the T (parts[0]) and the box (parts[1]) as they lie now."""
        part, box = parts
        if self._t_ok(part):
            self.moves = 0
            return self._begin('right' if self._box_ok(box) else 'left', parts, status)
        if not self._box_ok(box) and math.dist(box, T_PX) < CROWDED_PX:      # the box is in the way: it goes first
            if math.dist(part, GOAL_PX) < CROWDED_PX:
                return self._finish('the T lies at the goal and the box where the T must go')
            return self._begin('left', parts, status)
        if self.lying is None:
            return self._finish('cannot tell how the T lies')
        self.moves += 1
        if self.moves > MAX_MOVES:
            return self._finish(f'the T is still not in place after {MAX_MOVES} moves')
        turn = max(-math.pi / 2, min(math.pi / 2, wrap(T_RAD - self.lying)))
        self.corrected = math.dist(part, T_PX) <= T_OK_PX and abs(turn) <= T_LAID_RAD
        job = ('move', 'right', *t_grip(part, self.lying), self.lying - math.pi / 2,
               *t_grip(T_PX, self.lying + turn), turn)
        return [('say', f'T at {part[0]:.0f},{part[1]:.0f} lying {math.degrees(self.lying):.0f} deg: '
                        f'bring it to its place, turn {math.degrees(turn):.0f} deg')] + self._job('right', 'move', job, status)

    def _job(self, side, name, job, status):
        self.side, self.state, self.task = side, 'job', name
        self.seen = {k: status[side][k] for k in ('misses', 'lost', 'released', 'jobs', 'moved')}
        self.job, self.job_t = job, None
        return [('instruct', {'left': 'left_U', 'right': 'right_T'}[side])]

    def _begin(self, side, parts, status):
        self.task = 'grasp'
        self.side, self.state, self.retries = side, 'work', 0
        return self._look(parts, status) + [('instruct', {'left': 'left_U', 'right': 'right_T'}[side])]

    def _look(self, parts, status):
        self.seen = {k: status[self.side][k] for k in ('misses', 'lost', 'released')}
        self.work_t = None
        part = parts[0] if self.side == 'right' else parts[-1]
        said = f'{self.side}: part at {part[0]:.0f},{part[1]:.0f}'
        extra, angle = [], ()
        if self.mouth:
            said += f', opening at {math.degrees(self.mouth[1]):.0f} deg'
        if self.side == 'right':
            turn = (quarter(self.mouth[1] - MOUTH_RAD),) if self.mouth else ()
            extra = [('place', 'right', *place_xy(parts[-1], self.mouth), *turn)]
        elif self.mouth:
            angle = (self.mouth[1] - GRIP_OFFSET_RAD,)
        return extra + [('aim', self.side, *hand_xy(self.side, part), *angle), ('say', said)]

    def step(self, now, status, parts, hole=True, mouth=None, white=0, hand=False, lying=None):
        """parts: centres left to right, or None when the view could not be judged.
        hole: the dark outline of the box opening is visible, so nothing is in it.
        mouth: opening() of the box, or None. white: white_area() of the box.
        hand: a hand is over the table; seen twice in a row it stops the run.
        lying: lie() of the T, or None."""
        self.mouth, self.lying = mouth, lying
        if self.result:
            return []
        self.hands = self.hands + 1 if hand else 0
        if self.hands >= 2 and self.state != 'start':
            return self._finish('a hand is over the table: stopped')
        if self.state == 'start':
            if not parts:
                return []
            self.t0 = now
            if len(parts) != 2:
                return self._finish(f'expected the T and the box, saw {len(parts)} parts')
            return self._next(parts, status)
        if self._both_out(status):
            return self._finish('both arms are out: stopped')
        if now - self.t0 > TIME_LIMIT_S:
            return self._finish('time limit')
        mine = status[self.side]
        if self.state == 'work':
            if mine['released'] > self.seen['released']:
                self.state, self.t = 'back_off', now
                return [('say', f'{self.side}: released')]
            bad = mine['misses'] + mine['lost'] - self.seen['misses'] - self.seen['lost']
            if bad >= MISSES_BEFORE_RETRY[self.side] and mine['mode'] == 'PASS':
                return self._fold(now, mine, f'{bad} missed grasps')
            self.work_t = now if self.work_t is None else self.work_t
            if now - self.work_t > WORK_MAX_S and mine['mode'] == 'PASS':
                return self._fold(now, mine, f'no grasp in {WORK_MAX_S:.0f} s')
        elif self.state == 'job':
            if mine['jobs'] == self.seen['jobs']:             # not taken yet
                self.job_t = now if self.job_t is None else self.job_t
                if now - self.job_t > JOB_WAIT_S:
                    self.refused = self.refused + 1
                    if self.refused >= 2:
                        return self._finish(f'{self.side}: {self.task} was refused (out of reach?)')
                    return self._fold(now, mine, f'{self.task} not taken')
                return [self.job]
            self.refused = 0
            if mine['moved'] + mine['released'] > self.seen['moved'] + self.seen['released']:
                self.state, self.t = 'back_off', now
                return [('say', f'{self.side}: {self.task} done')]
            if mine['mode'] == 'PASS':
                return self._fold(now, mine, f'{self.task} failed')
        elif self.state == 'back_off' and mine['mode'] == 'RETRY':      # assist.py folds by itself
            self.state, self.t, self.before, self.refolds = 'fold', now, -1, 0
            return [('say', f'{self.side}: folding, check the result')]
        elif self.state == 'back_off' and now - self.t >= BACK_OFF_S and mine['mode'] == 'PASS':
            return self._fold(now, mine, 'check the result')
        elif self.state == 'fold':
            if mine['retries'] == self.before:            # request not taken yet
                if now - self.t > 1.0 and mine['mode'] == 'PASS':
                    self.t = now
                    return [('retry', self.side)]
            elif parts and self._folded(mine):
                return self._judge(now, status, parts, hole, white)
            elif mine['mode'] == 'PASS' and not self._folded(mine) and now - self.t > 1.0:
                # The policy took the arm out again before the camera check: fold once more.
                self.refolds += 1
                if self.refolds > MAX_RETRIES:
                    return self._finish('could not get a clear view of the table')
                self.t, self.before = now, mine['retries']
                return [('say', f'{self.side}: view blocked, fold again'), ('retry', self.side)]
        return []

    def idle(self, status):
        """Commands that keep the arm not in use folded and set the one in use free."""
        if self.result or self.side is None:
            return []
        other = 'left' if self.side == 'right' else 'right'
        return ([('unpark', self.side)] if status[self.side].get('parked') else []) + (
            [('park', other)] if not status[other].get('parked') else [])

    def _both_out(self, status):
        return all(s['tip_xyz_m'] and math.hypot(*s['tip_xyz_m'][:2]) > OUT_M for s in status.values())

    @staticmethod
    def _folded(arm):
        tip = arm['tip_xyz_m']
        return tip is not None and math.hypot(tip[0], tip[1]) < FOLDED_M

    def _fold(self, now, mine, why):
        self.refolds = 0
        self.state, self.t, self.before = 'fold', now, mine['retries']
        return [('say', f'{self.side}: fold, {why}'), ('retry', self.side)]

    @staticmethod
    def _box_ok(box):
        return math.dist(box, GOAL_PX) <= GOAL_OK_PX

    def _pick_box(self, box, status):
        return self._job('left', 'pick', ('pick', 'left', *hand_xy('left', box), self.mouth[1] - GRIP_OFFSET_RAD), status)

    def _judge(self, now, status, parts, hole, white):
        if self.task == 'move' and len(parts) == 2:
            return self._next(parts, status)
        if self.side == 'right' and len(parts) == 1 and self._box_ok(parts[0]) and white > INSERTED_MAX_PX:
            return self._finish('the T lies on the box but is not in it')
        if self.side == 'right' and len(parts) == 1 and self._box_ok(parts[0]) and not hole:
            return self._finish('done: the box opening is filled and no other part is on the table')
        if len(parts) != 2:
            return self._finish(f'unclear: {len(parts)} parts in view')
        if self.side == 'left' and self._box_ok(parts[1]) and not hole:
            return self._finish('the box is at the goal but its opening is not up: it fell over')
        off = quarter(self.mouth[1] - MOUTH_RAD) if self.mouth else 0.0
        if self.side == 'left' and self._box_ok(parts[1]) and abs(off) > MOUTH_OK_RAD and (
                self.straightened < MAX_STRAIGHTEN):
            self.straightened += 1
            return [('say', f'box at the goal but {math.degrees(off):.0f} deg off: take it again')] + self._pick_box(
                parts[1], status)
        if self.side == 'left' and self._box_ok(parts[1]):
            return [('say', f'box at the goal {parts[1][0]:.0f},{parts[1][1]:.0f}')] + self._next(parts, status)
        self.retries += 1
        if self.retries > MAX_RETRIES:
            return self._finish(f'{self.side}: gave up after {MAX_RETRIES} retries')
        if self.side == 'left' and self.mouth:                # the policy missed: take it from above
            return [('say', f'left: take the box at {parts[1][0]:.0f},{parts[1][1]:.0f} from above')] + self._pick_box(
                parts[1], status)
        if self.side == 'right' and not self._t_ok(parts[0]):  # the T was pushed away
            return self._next(parts, status)
        self.state, self.task = 'work', 'grasp'
        return self._look(parts, status)


def find_parts(image):
    """Centres of the white parts on the table in camera3, left to right."""
    import cv2
    import numpy as np
    a = cv2.resize(image, (640, 480)).astype(int)
    m = ((a.min(2) > 150) & (a.max(2) - a.min(2) < 60)).astype('uint8')
    m[:125] = 0; m[430:] = 0; m[:, 600:] = 0                 # table only
    m[:235, :200] = 0; m[:255, 480:] = 0                     # folded arms
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5)))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((15, 15)))
    n, _, s, c = cv2.connectedComponentsWithStats(m)
    return sorted((float(c[i][0]), float(c[i][1])) for i in range(1, n) if 450 < s[i, 4] < 3500)


def hole_visible(image, box):
    """True while the black outline around the box opening can be seen."""
    import cv2
    a = cv2.resize(image, (640, 480))
    u, v = (int(round(c)) for c in box)
    return int((a[v - 16:v + 17, u - 16:u + 17].max(2) < 110).sum()) > HOLE_DARK_PX


def opening(image, box):
    """Centre (px) and angle (rad, clockwise, modulo a quarter turn) of the dark square line
    around the box opening, or None when it is not clearly visible."""
    import cv2
    import numpy as np
    size, zoom = 24, 4
    u, v = (int(round(c)) for c in box)
    view = cv2.resize(image, (640, 480))[max(0, v - size):v + size + 1, max(0, u - size):u + size + 1]
    if view.shape[:2] != (2 * size + 1, 2 * size + 1):
        return None
    grey = cv2.resize(view.max(2), None, fx=zoom, fy=zoom, interpolation=cv2.INTER_CUBIC).astype('float32')
    mid = (grey.shape[0] - 1) / 2
    line = (cv2.morphologyEx(grey, cv2.MORPH_BLACKHAT, np.ones((21, 21))) > 45).astype('uint8')
    n, label, stat, centre = cv2.connectedComponentsWithStats(line)
    line = np.isin(label, [i for i in range(1, n) if stat[i, 4] > 40 and math.dist(centre[i], (mid, mid)) < 13 * zoom])
    if line.sum() < 250:
        return None
    smooth = cv2.GaussianBlur(grey, (0, 0), 2)
    gx, gy = cv2.Sobel(smooth, cv2.CV_32F, 1, 0), cv2.Sobel(smooth, cv2.CV_32F, 0, 1)
    total = ((gx + 1j * gy) ** 4 / np.maximum(np.hypot(gx, gy), 1e-3) ** 2)[line].sum()
    angle = float(np.angle(total) / 4 % (math.pi / 2))
    y, x = np.nonzero(line)
    turn = np.array([[math.cos(angle), math.sin(angle)], [-math.sin(angle), math.cos(angle)]])
    low, high = np.percentile(turn @ np.array([x, y]), [1, 99], axis=1)
    if not all(18 < side / zoom < 32 for side in high - low):    # 23-27 px in demos and runs
        return None
    cx, cy = turn.T @ ((low + high) / 2)
    return (u + (cx - mid) / zoom, v + (cy - mid) / zoom), angle


def white_area(image, box):
    """Size (px) of the white shape at box; larger than the box when the T lies on it."""
    import cv2
    import numpy as np
    a = cv2.resize(image, (640, 480)).astype(int)
    m = ((a.min(2) > 150) & (a.max(2) - a.min(2) < 60)).astype('uint8')
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5)))
    shapes = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    return max((cv2.contourArea(c) for c in shapes if cv2.pointPolygonTest(c, tuple(map(float, box)), False) >= 0),
               default=0.0)


T_SHAPE = (34.0, 16.0), (17.0, 19.0)     # px, bar and stem (width, length), fitted to demos and runs


def lie(image, part):
    """(direction of the stem in rad clockwise from image right, how T-like 0..1) or None."""
    import cv2
    import numpy as np
    size, zoom = 26, 3
    u, v = (int(round(c)) for c in part)
    view = cv2.resize(image, (640, 480))[max(0, v - size):v + size + 1, max(0, u - size):u + size + 1]
    if view.shape[:2] != (2 * size + 1, 2 * size + 1):
        return None
    view = cv2.resize(view, None, fx=zoom, fy=zoom, interpolation=cv2.INTER_CUBIC).astype(int)
    white = ((view.min(2) > 150) & (view.max(2) - view.min(2) < 65)).astype('uint8')
    n, label, stat, centre = cv2.connectedComponentsWithStats(white)
    if n < 2:
        return None
    i = 1 + int(np.argmax(stat[1:, 4]))
    white = label == i
    (width, thick), (neck, length) = T_SHAPE
    back = neck * length * (thick + length) / 2 / (width * thick + neck * length)

    def overlap(deg):
        f = np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])
        s, drawn = np.array([-f[1], f[0]]), np.zeros(white.shape, 'uint8')
        for low, high, half in ((-thick / 2, thick / 2, width / 2), (thick / 2 - 1, thick / 2 + length, neck / 2)):
            corners = [centre[i] + zoom * ((a - back) * f + b * s)
                       for a, b in ((low, -half), (high, -half), (high, half), (low, half))]
            cv2.fillPoly(drawn, [np.round(corners).astype('int32')], 1)
        return float((white & (drawn > 0)).sum() / (white | (drawn > 0)).sum())
    best = max(range(0, 360, 10), key=overlap)
    best = max(range(best - 9, best + 10), key=overlap)
    score, other = overlap(best), max(overlap(best + k) for k in (90, 180, 270))
    return (math.radians(best % 360), score) if score > 0.70 and score - other > 0.08 else None


def hand_visible(image):
    """A large skin-coloured area over the table: do not trust what the camera shows."""
    import cv2
    a = cv2.resize(image, (640, 480)).astype(int)[125:430, 200:600]
    b, g, r = a[..., 0], a[..., 1], a[..., 2]
    return int(((r > 120) & (r - b > 25) & (r - g > 15)).sum()) > 1500


def main():
    import json
    import time

    import cv2
    import numpy as np
    import rclpy
    from interfaces.msg import InferenceStatus
    from interfaces.srv import SendCommand
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('assist_auto')
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
    got, pubs, recent = {}, {}, []
    say = lambda text: print(time.strftime('%H:%M:%S', time.gmtime(time.time() + 9 * 3600)), text, flush=True)

    def put(key, value):
        got[key] = (time.monotonic(), value)
    for side in ('left', 'right'):
        node.create_subscription(String, f'/omx/{side}/assist/status',
                                 lambda m, s=side: put(s, json.loads(m.data)), qos)
        pubs[side] = node.create_publisher(String, f'/omx/{side}/assist/command', qos)
    node.create_subscription(InferenceStatus, '/task/inference_status', lambda m: put('inference', m), 10)
    node.create_subscription(CompressedImage, '/omx/cameras/camera3/image_raw/compressed',
                             lambda m: put('image', bytes(m.data)), qos_profile_sensor_data)
    client = node.create_client(SendCommand, '/task/command')

    def call(command, instruction=None):
        req = SendCommand.Request()
        req.command = command
        req.task_info = got['inference'][1].task_info
        if instruction:
            req.task_info.task_instruction = [instruction]
        if not client.wait_for_service(timeout_sec=3):
            return False
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        return bool(future.result() and future.result().success)

    def steady_parts():
        """Parts only when three looks in a row agree, so a moving arm is not judged."""
        if 'image' not in got or time.monotonic() - got['image'][0] > 0.5:
            recent.clear()
            return None
        image = cv2.imdecode(np.frombuffer(got['image'][1], np.uint8), 1)
        got['hand'] = hand_visible(image)
        if got['hand']:
            recent.clear()
            return None
        got['view'] = image
        recent.append(find_parts(image))
        del recent[:-3]
        same = (len(recent) == 3 and recent[0] and len({len(r) for r in recent}) == 1
                and all(math.dist(a, b) < 4 for r in recent[1:] for a, b in zip(recent[0], r)))
        return recent[-1] if same else None

    plan, running, last = AutoPlan(), False, 0.0
    say('waiting for Start')
    try:
        while not plan.result:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last < 0.2 or 'inference' not in got:
                continue
            last = now
            phase = got['inference'][1].inference_phase
            if phase != InferenceStatus.INFERENCING:
                if running:
                    say(f'the policy was stopped (phase {phase}); leaving')
                    return
                continue
            if any(s not in got or now - got[s][0] > 1.5 for s in ('left', 'right')):
                if running:
                    say('no assistant status; pausing the policy')
                    call(SendCommand.Request.STOP_INFERENCE)
                    return
                continue
            if not running:
                running = True
                say('policy running')
            parts = steady_parts()
            t_lies = None
            if parts and len(parts) == 2:                     # the T first, wherever it lies
                a, b = (lie(got['view'], p) for p in parts)
                if b and (not a or b[1] > a[1]):
                    parts, a = parts[::-1], b
                t_lies = a and a[0]
            hole = bool(parts) and hole_visible(got['view'], parts[-1])
            mouth = opening(got['view'], parts[-1]) if parts else None
            white = white_area(got['view'], parts[-1]) if parts else 0.0
            for action in plan.step(now, {s: got[s][1] for s in ('left', 'right')}, parts, hole, mouth, white,
                                    got.get('hand', False), t_lies) + plan.idle({s: got[s][1] for s in ('left', 'right')}):
                kind, rest = action[0], action[1:]
                if kind == 'say':
                    say(rest[0])
                elif kind in ('aim', 'place', 'pick', 'move'):
                    pubs[rest[0]].publish(String(data=' '.join([kind, *(f'{v:.4f}' for v in rest[1:])])))
                elif kind in ('retry', 'park', 'unpark'):
                    pubs[rest[0]].publish(String(data=kind))
                elif kind == 'instruct':
                    ok = call(SendCommand.Request.UPDATE_INSTRUCTION, rest[0])
                    say(f'instruction {rest[0]}: {"ok" if ok else "FAILED"}')
                    if not ok:
                        plan.result = 'instruction change failed'
                        call(SendCommand.Request.STOP_INFERENCE)
                elif kind == 'pause':
                    ok = call(SendCommand.Request.STOP_INFERENCE)
                    say('policy paused' if ok else 'PAUSE FAILED: press Stop')
    except KeyboardInterrupt:
        say('left; the policy is still running')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
