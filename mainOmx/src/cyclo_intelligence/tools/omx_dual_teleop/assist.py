#!/usr/bin/env python3
"""Opt-in grasp assistant between the policy and the smoother (follower-only).

  policy topic -> assist.py -> smoother.py -> gripper_guard.py -> arm_controller

It is the only writer of the smoother input, so the smoother speed limits and the
gripper range still apply to everything it sends. It publishes only in response to
a policy message: when the policy stops, it stops too and the smoother goes to WAIT.

  PASS     policy command unchanged
  ALIGN    small straight correction (a few cm at most) before closing on a part or
           before letting the box go; the hand path never goes below the target
  CLOSING  policy asked to close: keep closing and hold the arm still until the
           gripper settles (the policy often reopens within a second)
  HOLD     the gripper stopped on an object: stand still, then lift it slowly and place it
           at the demo release point (ALIGN). If that point cannot be reached, follow the
           policy's arm but ignore reopening until the hand is in
           the demo release zone, hold_max_s passes, or the operator says release
  RETRY    open, then fold slowly to the training start pose
  PARK     (command park) stay folded whatever the policy says, until unpark or a job: the
           policy once took the idle arm out again and upset the box (rand5_Test)

Commands, std_msgs/String on /omx/<side>/assist/command: release | retry | pass | park | unpark | aim X Y [ANGLE] | place X Y [TURN]
(aim: where the hand should grasp, m in the arm base frame; without it only height is corrected;
ANGLE: wrist direction joint5 - joint1 in rad, modulo a quarter turn, for a square part.
TURN: extra joint5 in rad while placing, for a box that stands turned),
pick X Y ANGLE (take a square part from straight above, then carry it to the place point) and
move X Y ANGLE X2 Y2 TURN (take the part from above, turn it by TURN and lay it down at X2 Y2;
this is how the demos first brought a randomly placed T to their usual spot). Both need a folded arm.
Status, JSON std_msgs/String on /omx/<side>/assist/status.

All numbers below come from the Task 7 demos (right_T, left_U; box goal at the
centre mark) and are UNVERIFIED on the robot. Not valid for other box goals or
for task_sobin_03. This is not an E-Stop and does no collision checking.
"""
import json
import math
import xml.etree.ElementTree as ET

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
CONFIG = {
    # held: gripper angle range while an object is between the fingers.
    # release_xy: hand position (m, arm base frame) where the demos opened.
    # lift_z: straight up to here after a grasp. approach: hand offsets from release_xy (m),
    # height (m) and joints on the way to the release; right = median of 36 demos at 3.2,
    # 2.7, 2.1, 1.6, 0.8 and 0 s before they opened. Going over the box at 0.110 m instead
    # folded the arm so far that it missed the opening (act6_Test). retreat: the approach
    # point to go back to after opening. keep_pitch: carry the box level, as gripped.
    # start: mean first frame of the demos of this arm's task.
    'right': {'held': (0.030, 0.200), 'hold_cmd': -0.066, 'release_xy': (0.108, 0.210),
              'start': [0.00, -1.54, 1.47, 1.47, 0.01, 0.69],
              # Closes above 0.054 m missed the T, closes at 0.035-0.045 m held it
              # (3 robot runs); the demo hand touched it at 0.033 (median).
              'fine_z': (0.075, 0.090),       # hover points just above the box: wait until exact
              'grasp_z': 0.034, 'grasp_pitch': 0.50, 'open_rad': 0.35,
              # The policy hand pushed and turned the T before it asked to close (rand4_Test), so
              # with an aim the last centimetres are taken over from this high; joint5 as in the
              # grasps that were inserted (act7, act12, rand2, rand3: 0.00-0.09).
              'take_over_z': 0.075, 'grasp_wrist': 0.04,
              'lift_z': 0.110, 'retreat': 2, 'approach': [
                  (0.008, -0.052, 0.096, [0.90, -0.12, 0.08, 1.40, 0.09]),
                  (0.004, -0.017, 0.093, [1.02, 0.11, -0.16, 1.51, 0.10]),
                  (0.001, -0.004, 0.087, [1.04, 0.23, -0.31, 1.55, 0.09]),
                  (0.000, 0.000, 0.079, [1.05, 0.31, -0.35, 1.56, 0.07]),
                  (0.000, 0.000, 0.072, [1.06, 0.34, -0.35, 1.56, 0.07]),
                  (0.000, 0.000, 0.066, [1.06, 0.39, -0.36, 1.56, 0.07])],
              'keep_pitch': False},
    # Left grasp_z: the demo hand touched the box at 0.021-0.033; at 0.043 the fingers
    # passed over it (act5_Test).
    # Left: empty closes on the robot stopped at 0.075-0.084 (2026-12-12 run); demo
    # grasps stopped at 0.083-0.143, 90 % of them at 0.089 or more. A box gripped
    # below 0.087 is therefore treated as a miss and left to the policy.
    # The upper ends only separate "stopped on something" from "still open": a box
    # gripped across its corner stopped at 0.163 (act2_Test) and must count as held.
    'left': {'held': (0.087, 0.300), 'hold_cmd': 0.078, 'release_xy': (0.132, -0.218),
             'start': [-0.03, -1.38, 1.43, 1.45, -0.01, 0.45],
             'fine_z': (0.0, 0.0),
             'grasp_z': 0.027, 'grasp_pitch': None, 'open_rad': 0.45,
             'take_over_z': None, 'grasp_wrist': None,
             'lift_z': 0.085, 'retreat': 0, 'approach': [
                 (0.0, 0.0, 0.085, [-0.982, 0.287, 0.005, 1.002, -0.413]),
                 (0.0, 0.0, 0.033, [-0.982, 0.287, 0.005, 1.002, -0.413])],
             'keep_pitch': True},
}
CLOSE_CMD, OPEN_CMD = 0.10, 0.20      # rad, policy gripper command thresholds
CLOSE_MIN_S, CLOSE_MAX_S = 0.6, 2.5   # s
SETTLE_S, SETTLE_RAD = 0.3, 0.01
OPEN_SUSTAIN_S = 0.3
HOLD_MAX_S = 20.0                     # longest demo hold was 12.1 s
LOST_S, LOST_MARGIN = 0.3, 0.01
RELEASE_RADIUS_M = 0.04
PLACE_SHIFT_M = 0.045
RETRY_OPEN_S, RETRY_VEL, RETRY_TOL, RETRY_MAX_S = 1.0, 0.3, 0.10, 12.0
ALIGN_VEL, ALIGN_MAX_S = 0.3, 6.0                            # rad/s, s
ALIGN_XY_M, ALIGN_DROP_M, ALIGN_JOINT_RAD = 0.04, 0.045, 0.8  # larger errors are left to the policy
ALIGN_SKIP_M = 0.004
TAKE_OVER_AGAIN_S = 0.2
# The policy command shakes at 2-6 Hz and the arm followed it (rand6_Test: 6 mrad rms). On the way
# to an aimed part a little lag does no harm: the last centimetres are the assistant's.
CALM_S = 0.2
# The hand was 35 deg off the box faces in act10_Test: it gripped the corners and put the box
# down turned, so the T did not fit. Larger turns than SKIP go up and over, not beside the box.
TURN_SKIP_RAD, TURN_MAX_RAD, TURN_CLEAR_Z, TURN_MAX_S = 0.12, 0.80, 0.085, 14.0
FINE_M, FINE_MAX_S = 0.0015, 3.0
# pick and move: 25 demos took a randomly placed T from above at pitch 1.45 and 0.027 m.
OVER_Z, PICK_Z, LAY_Z = 0.100, 0.027, 0.030
PICK_PITCHES = (1.45, 1.35, 1.25, 1.15)       # rad; far out the hand must tilt
FOLDED_M, WRIST_MAX_RAD = 0.12, math.radians(138)   # demos turned the wrist up to 181 deg
JOINT_RANGE = ((-1.4, 1.4), (-1.9, 1.5), (-1.6, 1.8), (-1.0, 2.0))
# After a grasp the policy jerked the box 3.5 cm sideways and 3 cm up in 0.4 s and it turned
# over in the gripper (act4_Test): stand still first, then carry it here, slowly.
CARRY_AFTER_S = 0.6
PLACE_JOINT_RAD, PLACE_MAX_S, PLACE_OPEN_S = 1.2, 35.0, 0.8
LIFT_VEL, CARRY_VEL = 0.15, 0.35      # rad/s, fastest joint: up and down / sideways
REACHED_M, SETTLE_MAX_S, BIAS_M, BIAS_GAIN = 0.005, 2.0, 0.02, 1.2
GAP_RESET_S = 1.0                     # a paused policy restarts from PASS
STATE_STALE_S = 0.3


def _origin(xyz, rpy):
    (cr, sr), (cp, sp), (cy, sy) = [(math.cos(a), math.sin(a)) for a in rpy]
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
            [-sp, cp * sr, cp * cr, xyz[2]], [0, 0, 0, 1]]


def _axis(a, q):
    n = math.sqrt(sum(v * v for v in a))
    x, y, z = (v / n for v in a)
    c, s, t = math.cos(q), math.sin(q), 1 - math.cos(q)
    return [[t * x * x + c, t * x * y - s * z, t * x * z + s * y, 0],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x, 0],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c, 0], [0, 0, 0, 1]]


def _mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def forward_kinematics(urdf, tip='end_effector_link'):
    """Return f(five joint angles) -> (x, y, z) of the tip, from the robot's own URDF."""
    root = ET.fromstring(urdf)
    parent = {j.find('child').get('link'): j for j in root.findall('joint')}
    if tip not in parent:
        raise ValueError(f'URDF has no {tip}')
    chain, link = [], tip
    while link in parent:
        joint = parent[link]
        origin = joint.find('origin')
        get = lambda name: [float(v) for v in (origin.get(name) if origin is not None and origin.get(name)
                                               else '0 0 0').split()]
        moving = joint.get('type') in ('revolute', 'continuous')
        chain.insert(0, (joint.get('name'), _origin(get('xyz'), get('rpy')),
                         [float(v) for v in joint.find('axis').get('xyz').split()] if moving else None))
        link = joint.find('parent').get('link')

    def solve(q):
        angle = dict(zip(JOINTS, q))
        m = [[float(i == j) for j in range(4)] for i in range(4)]
        for name, origin, axis in chain:
            m = _mul(m, origin)
            if axis:
                m = _mul(m, _axis(axis, angle[name]))
        return m[0][3], m[1][3], m[2][3]
    return solve


def quarter(angle):
    """The same direction of a square within +-45 deg."""
    return (angle + math.pi / 4) % (math.pi / 2) - math.pi / 4


def move_tip(tip, q, goal, most=0.45):
    """Joints that put the tip at goal, keeping hand pitch and wrist angle. None if not close by."""
    q, pitch = list(q), q[1] + q[2] + q[3]
    full = lambda v: [v[0], v[1], v[2], pitch - v[1] - v[2], q[4]]
    v = list(q[:3])
    for _ in range(30):
        here = tip(full(v))
        err = [g - h for g, h in zip(goal, here)]
        if max(abs(e) for e in err) < 2e-4:
            out = full(v)
            return out if max(abs(a - b) for a, b in zip(out, q)) <= most else None
        cols = []
        for i in range(3):
            w = list(v)
            w[i] += 1e-4
            cols.append([(a - b) / 1e-4 for a, b in zip(tip(full(w)), here)])
        cross = lambda a, b: [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
        dot = lambda a, b: sum(x * y for x, y in zip(a, b))
        det = dot(cols[0], cross(cols[1], cols[2]))
        if abs(det) < 1e-5:
            return None
        step = [dot(err, cross(cols[1], cols[2])) / det, dot(cols[0], cross(err, cols[2])) / det,
                dot(cols[0], cross(cols[1], err)) / det]
        v = [a + max(-0.1, min(0.1, d)) for a, d in zip(v, step)]
    return None


def in_range(q):
    return all(low <= v <= high for v, (low, high) in zip(q, JOINT_RANGE))


def stretched(tip, goal, pitch):
    """True when goal is too far for the two long links with the hand at this pitch."""
    side = lambda a, b, c: (lambda p: (p[0], p[2]))(tip([0.0, a, b, c, 0.0]))
    all_, pi = side(0, 0, 0), math.pi
    upper, fore, hand = ([(a - b) / 2 for a, b in zip(all_, side(*q))] for q in ((pi, -pi, 0), (0, pi, -pi), (0, 0, pi)))
    base = [t - u - f - h for t, u, f, h in zip(all_, upper, fore, hand)]
    c, s = math.cos(pitch), math.sin(pitch)
    wrist = (math.hypot(*goal[:2]) - c * hand[0] - s * hand[1], goal[2] + s * hand[0] - c * hand[1])
    return math.dist(wrist, base) > math.hypot(*upper) + math.hypot(*fore) - 0.001


def point_down(tip, goal, pitches=PICK_PITCHES, near=None):
    """Joints with the hand pointing down at goal, wrist straight; the first pitch that works.
    Stops at the first solution: the joint states wait while this runs (0.3 s is too long)."""
    around = math.atan2(goal[1], goal[0])
    seeds = [(near[1], near[2])] if near else []
    for pitch in pitches:
        if stretched(tip, goal, pitch):
            continue
        for a, b in seeds + [(0.2, 0.2), (-0.5, 0.8), (0.5, -0.3), (-1.2, 1.2), (0.0, 0.9), (0.4, -0.8)]:
            q = move_tip(tip, [around, a, b, pitch - a - b, 0.0], goal, 9.0)
            if q and in_range(q):
                return q
    return None


def turned(tip, q, goal, wrist):
    """q with joint5 - joint1 = wrist and the tip still at goal, or None."""
    q = q and move_tip(tip, q[:4] + [wrist + q[0]], goal, 9.0)
    return q if q and in_range(q) and abs(q[4]) <= WRIST_MAX_RAD else None


class AssistLogic:
    """Pure state machine: no ROS, caller supplies the clock."""

    def __init__(self, side, tip):
        self.cfg, self.tip = CONFIG[side], tip
        self.events = []
        self.holds = self.misses = self.lost = self.retries = self.aligns = self.released = 0
        self.aim = self.aim_angle = self.job = None
        self.turn, self.jobs, self.moved = 0.0, 0, 0
        self.place = self.cfg['release_xy']
        self.tried, self.keep_open, self.parked = -math.inf, False, False
        self.last_t = self.last_actual = None
        self.last_out = None
        self._to('PASS', 0.0, 'start')

    def _to(self, mode, now, why):
        self.mode, self.since = mode, now
        self.released += why == 'opened in the release zone'
        self.moved += why == 'laid down'
        self.events.append((now, mode, why))
        self.events = self.events[-20:]
        self.open_since = self.lost_since = None
        self.history = []
        if mode in ('PASS', 'RETRY'):
            self.job = None
        if mode == 'PASS':
            self.armed = False            # a new close needs the policy to open first
            self.reason = why

    def command(self, name, now):
        """Operator/assistant request. Returns (accepted, message)."""
        if name.startswith('aim'):
            try:
                x, y, *angle = (float(v) for v in name.split()[1:])
            except ValueError:
                return False, 'use: aim X Y [ANGLE]'
            if len(angle) > 1 or not all(math.isfinite(v) for v in angle):
                return False, 'use: aim X Y [ANGLE]'
            if not (math.isfinite(x) and math.isfinite(y) and 0.08 < math.hypot(x, y) < 0.32):
                return False, 'aim is outside 0.08-0.32 m from the base'
            self.aim, self.aim_angle = (x, y), angle[0] if angle else None
            self.keep_open = False
            return True, f'aim {x:.3f} {y:.3f}'
        if name.startswith('place'):
            try:
                x, y, *turn = (float(v) for v in name.split()[1:])
            except ValueError:
                return False, 'use: place X Y [TURN]'
            if len(turn) > 1 or not all(abs(v) <= TURN_MAX_RAD for v in turn):
                return False, f'turn must be within +-{TURN_MAX_RAD} rad'
            if not math.dist((x, y), self.cfg['release_xy']) <= PLACE_SHIFT_M:
                return False, 'place is too far from the demo release point'
            self.place, self.turn = (x, y), turn[0] if turn else 0.0
            return True, f'place {x:.3f} {y:.3f}'
        if name.startswith(('pick', 'move')):
            return self._command_job(name.split(), now)
        if name == 'park':
            if self.mode not in ('RETRY', 'PARK'):
                ok, text = self.command('retry', now)
                if not ok:
                    return ok, text.replace('retry', 'park')
            self.parked = True
            return True, 'park'
        if name == 'unpark':
            self.parked = False
            if self.mode == 'PARK':
                self._to('PASS', now, 'unpark command')
            return True, self.mode
        if name == 'release':
            if self.mode not in ('HOLD', 'CLOSING', 'ALIGN'):
                return False, f'nothing to release in {self.mode}'
            self._to('PASS', now, 'release command')
        elif name == 'retry':
            if self.mode in ('HOLD', 'RETRY') or (self.mode == 'ALIGN' and self.then == 'open'):
                return False, f'retry refused in {self.mode}' + (' (release first)' if self.mode == 'HOLD' else '')
            if self.last_out is None:
                return False, 'no policy command yet'
            # Start from where the arm is, not from a policy command it has not reached yet.
            arm = (self.last_actual or self.last_out)[:5]
            near = max(abs(a - b) for a, b in zip(arm, self.last_out)) < 0.15
            self.target = list(self.last_out) if near else list(arm) + [self.last_out[5]]
            self.retries += 1
            self._to('RETRY', now, 'retry command')
        elif name == 'pass':
            self._to('PASS', now, 'pass command')
        else:
            return False, f'unknown command {name!r}'
        return True, self.mode

    def _command_job(self, words, now):
        use = {'pick': 'pick X Y ANGLE', 'move': 'move X Y ANGLE X2 Y2 TURN'}.get(words[0])
        try:
            v = [float(w) for w in words[1:]]
        except ValueError:
            v = []
        if not use or len(v) != len(use.split()) - 1 or not all(math.isfinite(x) for x in v):
            return False, f'use: {use or "pick or move"}'
        if self.mode not in ('PASS', 'RETRY', 'PARK') or self.last_actual is None:
            return False, f'{words[0]} refused in {self.mode}'
        actual = self.last_actual
        if math.hypot(*self.tip(actual[:5])[:2]) > FOLDED_M:
            return False, 'fold the arm first'
        goal, step = v[:2], math.pi / 2 if words[0] == 'pick' else math.pi
        turn = v[5] if words[0] == 'move' else 0.0
        if abs(turn) > math.pi / 2 + 1e-3:
            return False, 'turn at most a quarter per move'
        low, high = (*goal, PICK_Z), (*goal, OVER_Z)
        down = point_down(self.tip, low)
        pitch = down and sum(down[1:4])
        over = down and point_down(self.tip, high, (pitch, *(p for p in (*PICK_PITCHES, 1.05) if p < pitch)), down)
        spot = lay = None
        if over and words[0] == 'move':                       # lay it down as level as it was taken
            spot = (*v[3:5], LAY_Z)
            lay = point_down(self.tip, spot, (pitch,), down)
        best = None
        for k in range(-3, 4) if over and (lay or not spot) else ():     # same grip, hand turned by k steps
            wrist = v[2] + k * step
            if abs(wrist + down[0]) > WRIST_MAX_RAD:
                continue
            a, b = turned(self.tip, down, low, wrist), turned(self.tip, over, high, wrist)
            c = turned(self.tip, lay, spot, wrist + turn) if spot else a
            if a and b and c and (best is None or max(abs(a[4]), abs(c[4])) < best[0]):
                best = max(abs(a[4]), abs(c[4])), a, b, wrist
        if best is None:
            return False, 'out of reach'
        _, down, over, wrist = best
        self.jobs += 1
        self.aim, self.keep_open, self.parked = None, False, False      # the part will not be there any more
        self._start_path(actual, [((*goal, OVER_Z), over, CARRY_VEL), ((*goal, PICK_Z), down, LIFT_VEL)],
                         self.cfg['start'][5], 'close', now, f'{words[0]} from above', check=False)
        self.limit = PLACE_MAX_S
        self.job = (words[0], v[3:5], wrist + turn) if words[0] == 'move' else (words[0],)
        return True, self.mode

    def _start_lay(self, actual, now):
        """Second half of move: up, over, turn, lay down, let go, up."""
        _, spot, wrist = self.job
        here, pitch = self.tip(actual[:5]), sum(actual[1:4])
        pitches = (pitch, pitch - 0.1, pitch - 0.2, pitch - 0.3)
        points = (*here[:2], OVER_Z), (*spot, OVER_Z), (*spot, LAY_Z)
        up, over, down = (turned(self.tip, point_down(self.tip, p, pitches, actual), p, w)
                          for p, w in zip(points, (actual[4] - actual[0], wrist, wrist)))
        if not (up and over and down):
            return False
        path = [((*here[:2], OVER_Z), up, LIFT_VEL), ((*spot, OVER_Z), over, CARRY_VEL), ((*spot, LAY_Z), down, LIFT_VEL)]
        return self._start_path(actual, path, self.cfg['hold_cmd'], 'open', now, 'turn and lay down', back=path[1])

    def in_release_zone(self, actual):
        x, y, _ = self.tip(actual[:5])
        return math.dist((x, y), self.cfg['release_xy']) < RELEASE_RADIUS_M

    def step(self, policy, actual, now):
        """One policy message -> one output. actual=None means no fresh joint state."""
        dt = 0.0 if self.last_t is None else now - self.last_t
        if dt > GAP_RESET_S and self.mode != 'PASS':
            self._to('PASS', now, 'policy paused')
        self.last_t, self.last_actual = now, actual
        if self.mode == 'PARK':              # one fixed pose: needs no joint state
            self.last_out = list(self.cfg['start'])
            return list(self.last_out)
        if actual is None:
            if self.mode != 'PASS':
                self._to('PASS', now, 'joint state stale')
            self.last_out = list(policy)
            return list(policy)
        out = getattr(self, '_' + self.mode.lower())(policy, actual, now, min(dt, 0.05))
        self.last_out = out
        return list(out)

    def _sustained_open(self, policy, now):
        if policy[5] <= OPEN_CMD:
            self.open_since = None
            return False
        self.open_since = now if self.open_since is None else self.open_since
        return now - self.open_since >= OPEN_SUSTAIN_S

    def _pass(self, policy, actual, now, dt):
        if policy[5] > OPEN_CMD and actual[5] > OPEN_CMD:
            self.armed = True
        guided = self.aim and self.cfg['take_over_z']
        if guided and self.armed and not self.keep_open and now - self.tried >= TAKE_OVER_AGAIN_S:
            here = self.tip(actual[:5])
            if here[2] <= self.cfg['take_over_z'] and math.dist(here[:2], self.aim) <= ALIGN_XY_M:
                self.tried = now
                if self._start_take_over(actual, here, now):
                    return self._align(policy, actual, now, dt)
        if guided and self.armed and policy[5] < CLOSE_CMD and (
                math.dist(self.tip(actual[:5])[:2], self.aim) > ALIGN_XY_M):
            self.keep_open = True            # it would take the part by a wrong side (rand4_Test)
            self.misses += 1
            self._to('PASS', now, 'close refused: too far from the part')
        if self.aim and self.last_out:
            part = 1 - math.exp(-dt / CALM_S)
            policy = [a + part * (b - a) for a, b in zip(self.last_out[:5], policy)] + [policy[5]]
        if self.keep_open:
            return policy[:5] + [max(policy[5], self.cfg['open_rad'])]
        if self.armed and policy[5] < CLOSE_CMD:
            x, y, z = self.tip(actual[:5])
            goal = (*(self.aim or (x, y)), self.cfg['grasp_z'])
            if self._start_align(actual, goal, self.cfg['open_rad'], now):
                return self._align(policy, actual, now, dt)
            self._to('CLOSING', now, 'policy closes')
            self.frozen = list(policy[:5])
            return self.frozen + [self.cfg['hold_cmd']]
        return policy

    def _start_take_over(self, actual, here, now):
        """Up, over the part, straight down with the hand as in the demos, then close."""
        goal, clear = (*self.aim, self.cfg['grasp_z']), max(here[2], TURN_CLEAR_Z)
        ready = list(actual[:4]) + [self.cfg['grasp_wrist']]
        ready[3] += self.cfg['grasp_pitch'] - sum(ready[1:4])
        path, q = [], ready
        for point in ((*here[:2], clear), (*goal[:2], clear), goal):
            q = move_tip(self.tip, q, point, PLACE_JOINT_RAD)
            if not q:
                return False
            path.append((point, q, ALIGN_VEL))
        return self._start_path(actual, path, self.cfg['open_rad'], 'close', now,
                                f'take over {math.dist(here[:2], goal[:2]) * 100:.1f} cm from the part')

    def _start_align(self, actual, goal, grip, now):
        """Correct the hand before closing. False when the error is tiny, large or unreachable."""
        here = self.tip(actual[:5])
        side, drop = math.dist(here[:2], goal[:2]), here[2] - goal[2]
        if side > ALIGN_XY_M or abs(drop) > ALIGN_DROP_M or (
                max(side, abs(drop)) < ALIGN_SKIP_M and self.aim_angle is None):
            return False
        ready = list(actual[:5])
        if self.cfg['grasp_pitch'] is not None:
            ready[3] += max(-0.4, min(0.4, self.cfg['grasp_pitch'] - sum(ready[1:4])))
        turn, path = 0.0, []
        if self.aim_angle is not None:
            level = move_tip(self.tip, ready, goal, PLACE_JOINT_RAD)
            turn = quarter(self.aim_angle - (level[4] - level[0])) if level else 0.0
        if abs(turn) > TURN_SKIP_RAD:
            clear = max(here[2], TURN_CLEAR_Z)
            up = move_tip(self.tip, ready, (*here[:2], clear), PLACE_JOINT_RAD)
            over = up and move_tip(self.tip, up[:4] + [up[4] + turn], (*goal[:2], clear), PLACE_JOINT_RAD)
            last = over and move_tip(self.tip, over, goal, PLACE_JOINT_RAD)
            if last and self._start_path(
                    actual, [((*here[:2], clear), up, ALIGN_VEL), ((*goal[:2], clear), over, ALIGN_VEL),
                             (goal, last, ALIGN_VEL)], grip, 'close', now,
                    f'{side * 100:.1f} cm sideways, {drop * 100:.1f} cm down, wrist {math.degrees(turn):.0f} deg'):
                return True
        elif max(side, abs(drop)) < ALIGN_SKIP_M:
            return False
        over = (goal[0], goal[1], max(here[2], goal[2]))
        first = move_tip(self.tip, ready, over, PLACE_JOINT_RAD)
        last = first and move_tip(self.tip, first, goal, PLACE_JOINT_RAD)
        return bool(last) and self._start_path(
            actual, [(over, first, ALIGN_VEL), (goal, last, ALIGN_VEL)], grip, 'close', now,
            f'{side * 100:.1f} cm sideways, {drop * 100:.1f} cm down')

    def _start_place(self, actual, now, why):
        """Lift straight up, follow the demo approach to the release point, open, go back."""
        (x, y, z), lift = self.tip(actual[:5]), self.cfg['lift_z']
        for near in (1.0, 0.9, 0.8):                          # far out, lift and pull in a little
            up = move_tip(self.tip, actual[:5], (near * x, near * y, lift), PLACE_JOINT_RAD)
            if up:
                break
        else:
            return False
        half = ((1 + near) / 2 * x, (1 + near) / 2 * y, (z + lift) / 2)   # keeps the lift straight
        mid = move_tip(self.tip, actual[:5], half, PLACE_JOINT_RAD)
        path = ([(half, mid, LIFT_VEL)] if mid else []) + [((near * x, near * y, lift), up, LIFT_VEL)]
        pitch = sum(actual[1:4])
        for k, (dx, dy, height, ready) in enumerate(self.cfg['approach']):
            ready = list(ready)
            ready[4] += self.turn
            if self.cfg['keep_pitch']:
                ready[3] += max(-0.3, min(0.3, pitch - sum(ready[1:4])))
            goal = (self.place[0] + dx, self.place[1] + dy, height)
            for tilt in (0.0, 0.15, 0.3, 0.45):               # near full reach: tilt less
                q = move_tip(self.tip, ready[:3] + [ready[3] - tilt, ready[4]], goal, PLACE_JOINT_RAD)
                if q:
                    break
            else:
                return False
            path.append((goal, q, LIFT_VEL if k > self.cfg['retreat'] else CARRY_VEL))
        return self._start_path(actual, path, self.cfg['hold_cmd'], 'open', now, why)

    def _start_path(self, actual, path, grip, then, now, why, back=None, check=True):
        if check and then == 'close' and max(abs(a - b) for a, b in zip(path[0][1], actual[:5])) > ALIGN_JOINT_RAD:
            return False
        self.path, self.grip, self.then = list(path), grip, then
        self.limit = PLACE_MAX_S if then == 'open' else TURN_MAX_S if len(path) > 2 else ALIGN_MAX_S
        self.back = back or (path[self.cfg['retreat'] - len(self.cfg['approach'])] if then == 'open' else None)
        self.done = 'laid down' if back else 'opened in the release zone'
        # Go on from the last command, not from the sagging arm: it would sag once more.
        last = self.last_out[:5] if self.last_out else actual[:5]
        near = max(abs(a - b) for a, b in zip(last, actual[:5])) < 0.15
        self.target, self.bias, self.t_there, self.opened = list(last if near else actual[:5]), [0.0] * 3, None, False
        self.aligns += 1
        self._to('ALIGN', now, f'{then}: {why}')
        return True

    def _align(self, policy, actual, now, dt):
        limit = self.limit
        if self.then == 'open' and not self.opened:
            if actual[5] < self.cfg['held'][0] - LOST_MARGIN:
                self.lost_since = now if self.lost_since is None else self.lost_since
                if now - self.lost_since >= LOST_S:
                    self.lost += 1
                    self._to('PASS', now, 'object lost')
                    return policy
            else:
                self.lost_since = None
        goal, q, speed = self.path[0]
        here = self.tip(actual[:5])
        if self.t_there is not None:
            # The arm sags up to 17 mm below its command: add the measured error, limited.
            self.bias = [max(-BIAS_M, min(BIAS_M, b + (g - h) * BIAS_GAIN * dt))
                         for b, g, h in zip(self.bias, goal, here)]
        want = move_tip(self.tip, q, [g + b for g, b in zip(goal, self.bias)], PLACE_JOINT_RAD) or q
        far = max(abs(b - a) for a, b in zip(self.target, want))
        part = 1.0 if far <= speed * dt else speed * dt / far
        self.target = [a + part * (b - a) for a, b in zip(self.target, want)]
        if part == 1.0 and self.t_there is None:
            self.t_there = now
        error = math.dist(here, goal)
        low, high = self.cfg['fine_z']
        fine = self.then == 'open' and not self.opened and low <= goal[2] <= high
        there = self.t_there is not None and now - self.t_there >= 0.3 and (
            error < (FINE_M if fine else REACHED_M) or now - self.t_there >= (FINE_MAX_S if fine else SETTLE_MAX_S))
        expired = now - self.since >= limit
        if there and self.opened:                             # hand is back up
            # Fold at once: with the policy in between the hand came down again and hit the T
            # it had just laid down (rand4_Test).
            self._to('PASS', now, self.done)
            self._to('RETRY', now, 'fold after letting go')
            self.target = list(self.target[:5]) + [self.grip]
            return self._retry(policy, actual, now, dt)
        if there and len(self.path) > 1:
            self.path.pop(0)
            self.t_there = None
            if error >= REACHED_M:                            # not reached: that bias means nothing further on
                self.bias = [0.0] * 3
        elif there or (expired and self.then == 'close'):
            if self.then == 'close':
                self._to('CLOSING', now, f'aligned, {error * 1000:.0f} mm off')
                self.frozen = list(self.target)
                return self.frozen + [self.cfg['hold_cmd']]
            if self.grip == self.cfg['hold_cmd']:             # at the goal: let go
                self.grip, self.t_open, self.off = self.cfg['open_rad'], now, error
            elif now - self.t_open >= PLACE_OPEN_S:
                self.path, self.t_there, self.opened = [self.back], None, True     # keep the sag correction
        elif expired:
            self._to('PASS', now, 'place time limit')
            return policy
        return list(self.target) + [self.grip]

    def _closing(self, policy, actual, now, dt):
        self.history = [(t, g) for t, g in self.history if now - t <= SETTLE_S] + [(now, actual[5])]
        grips = [g for _, g in self.history]
        # Not settled while still wide open: the gripper starts moving about 0.3 s late.
        settled = (now - self.history[0][0] >= SETTLE_S * 0.8 and max(grips) - min(grips) < SETTLE_RAD
                   and actual[5] < self.cfg['held'][1] + 0.05)
        elapsed = now - self.since
        if (elapsed >= CLOSE_MIN_S and settled) or elapsed >= CLOSE_MAX_S:
            low, high = self.cfg['held']
            if low <= actual[5] <= high:
                self.holds += 1
                self.carried = False
                self._to('HOLD', now, f'object at {actual[5]:.3f} rad')
                return self._hold(policy, actual, now, dt)
            self.misses += 1
            self._to('PASS', now, f'missed, gripper {actual[5]:.3f} rad')
            return policy
        return self.frozen + [self.cfg['hold_cmd']]

    def _hold(self, policy, actual, now, dt):
        if actual[5] < self.cfg['held'][0] - LOST_MARGIN:
            self.lost_since = now if self.lost_since is None else self.lost_since
            if now - self.lost_since >= LOST_S:
                self.lost += 1
                self._to('PASS', now, 'object lost')
                return policy
        else:
            self.lost_since = None
        if now - self.since < CARRY_AFTER_S:
            return self.frozen + [self.cfg['hold_cmd']]
        if not self.carried:
            self.carried = True
            if self.job and self.job[0] == 'move':
                if self._start_lay(actual, now):
                    return self._align(policy, actual, now, dt)
                self._to('PASS', now, 'cannot lay it down')
                return policy
            if self._start_place(actual, now, 'lift slowly and carry to the goal'):
                return self._align(policy, actual, now, dt)
        if self._sustained_open(policy, now):
            why = ('opened in the release zone' if self.in_release_zone(actual) else
                   'hold time limit' if now - self.since >= HOLD_MAX_S else None)
            if why and self._start_place(actual, now, why):
                return self._align(policy, actual, now, dt)
            if why:
                self._to('PASS', now, why)
                return policy
        return list(policy[:5]) + [self.cfg['hold_cmd']]

    def _retry(self, policy, actual, now, dt):
        elapsed, goal = now - self.since, self.cfg['start']
        self.target[5] = goal[5]          # the smoother limits the opening speed
        if elapsed >= RETRY_OPEN_S:
            # One straight joint-space line: all joints arrive together. Moving each
            # joint at the same rate instead dips the fingertip up to 44 mm (checked
            # with the URDF on 73 recorded poses; the straight line never dips).
            far = max(abs(b - a) for a, b in zip(self.target[:5], goal[:5]))
            part = 1.0 if far <= RETRY_VEL * dt else RETRY_VEL * dt / far
            self.target[:5] = [a + part * (b - a) for a, b in zip(self.target[:5], goal[:5])]
        done = max(abs(a - b) for a, b in zip(actual[:5], goal[:5])) < RETRY_TOL
        if done or elapsed >= RETRY_MAX_S:
            self._to('PASS', now, 'retry: at start pose' if done else 'retry: time limit')
            if self.parked:
                self._to('PARK', now, 'parked')
                return list(self.cfg['start'])
            return policy
        return list(self.target)

    def status(self, actual, now):
        tip = [round(v, 3) for v in self.tip(actual[:5])] if actual else None
        return {'mode': self.mode, 'for_s': round(now - self.since, 1), 'holds': self.holds,
                'misses': self.misses, 'lost': self.lost, 'retries': self.retries,
                'aligns': self.aligns, 'jobs': self.jobs, 'moved': self.moved, 'released': self.released, 'parked': self.parked, 'aim_xy_m': self.aim,
                'gripper_rad': round(actual[5], 3) if actual else None, 'tip_xyz_m': tip,
                'in_release_zone': self.in_release_zone(actual) if actual else None,
                'events': [f'{now - t:.1f}s ago {m}: {w}' for t, m, w in self.events[-6:]]}


def main():
    import time

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    def pick(names, values):
        row = dict(zip(names, values))
        out = [row.get(j, math.nan) for j in JOINTS]
        return out if all(math.isfinite(v) for v in out) else None

    class Assist(Node):
        def __init__(self):
            super().__init__('assist')
            side = self.declare_parameter('side', '').value
            source = self.declare_parameter('input_topic', '').value
            target = self.declare_parameter('output_topic', '').value
            urdf = self.declare_parameter('robot_description', '').value
            if side not in CONFIG or not source or not target or source == target:
                raise ValueError('side, input_topic and output_topic must be set and differ')
            self.logic = AssistLogic(side, forward_kinematics(urdf))
            self.actual, self.t_actual, self.mode = None, 0.0, 'PASS'
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
            self.pub = self.create_publisher(JointTrajectory, target, qos)
            self.status_pub = self.create_publisher(String, f'/omx/{side}/assist/status', qos)
            self.create_subscription(JointTrajectory, source, self.on_policy, qos)
            self.create_subscription(JointState, f'/omx/{side}/follower/joint_states', self.on_state, 10)
            self.create_subscription(String, f'/omx/{side}/assist/command', self.on_command, qos)
            self.create_timer(0.2, self.on_status)
            self.get_logger().info(f'{source} -> {target} ({side}); UNVERIFIED demo-derived limits')

        def fresh(self, now):
            return self.actual if now - self.t_actual < STATE_STALE_S else None

        def on_state(self, msg):
            values = pick(msg.name, msg.position)
            if values:
                self.actual, self.t_actual = values, time.monotonic()

        def on_policy(self, msg):
            policy = pick(msg.joint_names, msg.points[0].positions) if msg.points else None
            if policy is None:
                return
            now = time.monotonic()
            out = JointTrajectory()
            out.joint_names = JOINTS
            point = JointTrajectoryPoint()
            point.positions = self.logic.step(policy, self.fresh(now), now)
            out.points = [point]
            self.pub.publish(out)
            if self.logic.mode != self.mode:
                self.mode = self.logic.mode
                self.get_logger().info(f'{self.mode}: {self.logic.events[-1][2]}')

        def on_command(self, msg):
            ok, text = self.logic.command(msg.data.strip(), time.monotonic())
            self.get_logger().info(f'command {msg.data!r}: {"accepted" if ok else "refused"}, {text}')

        def on_status(self):
            now = time.monotonic()
            self.status_pub.publish(String(data=json.dumps(self.logic.status(self.fresh(now), now))))

    rclpy.init()
    node = Assist()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
