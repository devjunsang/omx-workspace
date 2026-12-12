"""Scripted two-arm T-into-U assembly with perceive-act-verify loops (no learned models).

Left arm (U, socket): bring the opening up with forward quarter turns at a station in
front of the left arm, then place it at the docking pose (Task_5 position; yaw along the
right arm's radial so the T's leg, held by its head faces, lines up with the square hole).
Right arm (T): turn a standing or inverted T onto its side, lay it at a staging spot with
its leg pointing away from the right arm, grasp the head from the robot side, tip the
leg straight down and lower it into the socket. Every step is checked by perceiving the
blocks again; failed steps are retried a bounded number of times.
"""
from contextlib import nullcontext
from dataclasses import dataclass, field
import math
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

from .cameras import load_cameras
from .perception import assembly_check, detect_blocks, rebuild_block
from . import face_vision, wrist
from .skills import block_points, PlanError, Skills, TOP_DOWN_REACH_M, VERTICAL

# Task_5 recorded female position (configs/recorded_layouts.json, settled), World m.
SOCKET_TARGET_XY = np.array([0.0054, -0.0717])
SOCKET_XY_TOLERANCE_M = 0.006
SOCKET_YAW_TOLERANCE_RAD = math.radians(3.0)
# Hardware (rough_socket): after the left arm placed the socket opening up, the right arm
# docks at the socket's perceived pose, so a looser placement is accepted (user decision
# 2026-12-12: place once and go on with the right arm). Starting values, UNVERIFIED.
ROUGH_SOCKET_XY_TOLERANCE_M = 0.030
# parallel (hardware): both arms act at once only when the socket is on the left arm's side,
# the T on the right arm's side, each within its own arm's top-down reach, the T off the
# docking spot, and the two blocks at least this far apart (user decision 2026-12-12).
PARALLEL_MIN_GAP_M = 0.12
# Hardware assembly check: the real fixed-camera silhouettes fit the stack at 0.776-0.781
# after a confirmed insertion (043317Z, socket alone 0.726-0.729) and never above the
# socket-alone fit before one, so the 0.84 twin threshold is lowered; the +0.04 gain over
# the socket-alone fit, the loose-T test and the wrist rim check stay. UNVERIFIED.
REAL_ASSEMBLED_MIN_IOU = 0.75
ROUGH_SOCKET_YAW_TOLERANCE_RAD = math.radians(15.0)  # unused since v5 (yaw not checked)
# Work spots on the mat at 0.2 m from each arm's base.
TURN_STATION_BEARING_RAD = math.radians(75)
STAGING_BEARING_RAD = math.radians(105)
STATION_RADIUS_M = 0.2
STAGING_REACH_M = (0.15, 0.245)  # T head distance from the right joint1 for docking
CLEARANCE_M = 0.075  # free spots keep this from other blocks (centres)
TARGET_CLEARANCE_M = 0.07
BLOCKING_T_M = 0.065  # a T this close to the docking spot is moved before the socket
MAT_SPOT_AREA = ((-0.25, 0.25), (-0.16, 0.12))
LEG_OUTWARD_MIN_COS = math.cos(math.radians(5.0))  # lean grasp needs the leg radial
MAX_STEPS = 12
SPOT_TRIALS = 24  # free spots tried for a reachable destination roll
MAX_ROUNDS = 3
WRIST_MIN_IOU = 0.85  # accept a wrist refinement only with a tight silhouette fit
WRIST_MAX_SHIFT_M = 0.015
# Socket top-down grasp as in the real Task_6 demonstrations (median of 24 good holds):
# approach pitched 84 deg, finger-pad centre 2 mm below the socket top. UNVERIFIED.
SOCKET_GRASP_PITCH = math.radians(84.0)
SOCKET_PAD_BELOW_TOP_M = 0.002
RIM_UP_DARK = 0.3  # wrist look-down: dark rim fraction of an upward opening (~0.6)
RIM_NOT_UP_DARK = 0.1
# pose_free_rim (hardware): enclosed dark rim in the look-down view (wrist.enclosed_dark_fraction).
# Real 2026-12-12: up 0.10-0.11, closed faces 0.0. The band check alone missed a clearly
# upward socket when the pose estimate was off and turned it over.
ENCLOSED_UP = 0.05
ENCLOSED_NOT_UP = 0.02
RIM_COVERED_DARK = 0.15  # after insertion the T head hides the socket rim  # socket fix-up and docking rounds
# Hand-over spots inside both arms' top-down reach, clear of the socket target.
HANDOVER_XY = {'female': np.array([-0.03, -0.11]), 'male': np.array([0.02, -0.13])}


class NeedsOtherArm(RuntimeError):
    """In a parallel phase, a step needs the other arm: finish it after the other arm."""


@dataclass
class Outcome:
    """Result of one arm's task."""

    success: bool
    steps: list = field(default_factory=list)
    reason: str = ''


def _rotation(block):
    return Rotation.from_quat(np.roll(block.quat_wxyz, -1))


def _top_z(part, rotation, origin):
    return block_points(part, rotation, origin)[:, 2].max()


class Assembly:
    """Perceive-act-verify controller for both arms on one rig."""

    def __init__(self, rig, config, log=print, *, socket_top_outline=False, rough_socket=False,
                 single_view_fallback=False, pose_free_rim=False, parallel=False,
                 assembled_min_iou=None, pregrasp=False, reuse_perception=True):
        self.rig, self.config, self.log = rig, config, log
        # Parallel phase: both workers start from the deciding perception, and the right arm
        # docks from the left arm's last look (v7). False reproduces v6 (each looks again).
        self.reuse_perception = reuse_perception
        self.pregrasp = pregrasp  # parallel: the right arm holds the T while the socket goes
        self._held_t = None  # Held T lifted at the staging spot, waiting to dock
        self.assembled_min_iou = assembled_min_iou
        self.parallel = parallel
        self._phase = threading.local()  # .side: the only arm this thread may move
        self.pose_free_rim = pose_free_rim
        self.single_view_fallback = single_view_fallback
        self.socket_top_outline = socket_top_outline
        self.rough_socket = rough_socket
        self.socket_placed_up = False  # the left arm itself just put the socket opening up
        self.socket_pose = None  # rough_socket: (xy, yaw) where the ready socket actually is
        self.mat_z = config['mat_m'][2]
        self.cameras = load_cameras(config)
        self.left = Skills(rig, 'left', self.mat_z, log)
        self.right = Skills(rig, 'right', self.mat_z, log)
        self.found = {}
        right_base = self.right.arm.base_xy
        bearing = math.atan2(*(SOCKET_TARGET_XY - right_base)[::-1])
        self.socket_yaw = bearing  # mod pi/2 matters (square hole)
        # The T head (28 x 24) must sit square on the socket body (28 x 24) as in the
        # demonstrations (52/53 real Task_5 ends). At insertion the gripped head axis is
        # tangential, so the socket's same local axis must be tangential too.
        self.socket_x_radial = True

    def free_spot(self, skills, bearing, moving, avoid_target=True):
        """Mat spot near (bearing, 0.2 m) from an arm, clear of the other blocks."""
        return self.free_spots(skills, bearing, moving, avoid_target)[0]

    def free_spots(self, skills, bearing, moving, avoid_target=True):
        """All clear mat spots around (bearing, 0.2 m), cheapest first."""
        others = [self._grasp_point(b)[:2] for kind, b in self.found.items() if kind != moving]
        if avoid_target:
            others.append(SOCKET_TARGET_XY)
        spots = []
        for d_bearing in np.radians(np.arange(-45, 46, 5)):
            for radius in (0.2, 0.19, 0.21, 0.18, 0.22, 0.17, 0.23):
                angle = bearing + d_bearing
                xy = skills.arm.base_xy + radius * np.array([math.cos(angle), math.sin(angle)])
                (x0, x1), (y0, y1) = MAT_SPOT_AREA
                if not (x0 <= xy[0] <= x1 and y0 <= xy[1] <= y1):
                    continue
                gaps = [np.linalg.norm(xy - o) for o in others]
                needed = [TARGET_CLEARANCE_M if avoid_target and k == len(others) - 1
                          else CLEARANCE_M for k in range(len(others))]
                if any(g < n for g, n in zip(gaps, needed)):
                    continue
                spots.append((abs(d_bearing) + 3 * abs(radius - STATION_RADIUS_M), xy))
        if not spots:
            raise PlanError(f'no free spot for the {moving} near the {skills.side} arm')
        return [xy for _, xy in sorted(spots, key=lambda item: item[0])]

    def spot_with_roll(self, skills, bearing, moving, grasp, make_destination):
        """First free spot whose destination roll a grasp roll can reach.

        `grasp` is (part, rotation, origin, point, pitch, closing); `make_destination(xy)`
        builds the destination function. The required joint5 roll follows the spot's
        bearing, so moving the spot along the arc brings a clamped roll back in range.
        """
        for xy in self.free_spots(skills, bearing, moving)[:SPOT_TRIALS]:
            destination = make_destination(xy)
            try:
                skills.choose_roll(*grasp, destination)
            except PlanError:
                continue
            return xy, destination
        raise PlanError(f'{skills.side}: no free spot keeps the {moving} roll reachable')

    # ------------------------------------------------------------------- perception
    def perceive(self):
        """Arms out of view, then blocks keyed by kind (best estimate each)."""
        reuse = getattr(self, '_reuse', {}).pop(self._solo() or 'main', None)
        if reuse is not None:  # a perception just made for this thread (parallel flow)
            return reuse
        blocks, diagnostics = detect_blocks(self.rig.images(), self.cameras, self.config,
                                            getattr(self, 'single_view_fallback', False))
        found = {}
        for block in blocks:
            found.setdefault(block.kind, block)
        self.found = found
        male = found.get('male')
        wanted = None if male is None else self.head_axis_wants_x_radial(male)
        if wanted is not None and wanted != self.socket_x_radial:
            self.socket_x_radial = wanted
            self.log(f'socket body turned to match the T head grasp '
                     f'({"x" if wanted else "y"} axis radial)')
        if not hasattr(self, '_last_perception'):
            self._last_perception = {}
        self._last_perception[self._solo() or 'main'] = (found, diagnostics, time.monotonic())
        return found, diagnostics

    def _vertical_grasp_point(self, part, rotation, origin, centre):
        point = np.array(centre, float)
        top = _top_z(part, rotation, origin)
        if part == 'female':
            # Real Task_6 demonstrations: finger-pad centre 24-27 mm above the mat on the
            # 27 mm socket, i.e. about 2 mm below its top (starting value, UNVERIFIED).
            point[2] = max(top - SOCKET_PAD_BELOW_TOP_M, self.mat_z + 0.012)
            return point
        point[2] = max(min(point[2] + 0.004, top - 0.009), self.mat_z + 0.012)
        return point

    # ------------------------------------------------------------------------ socket
    def socket_target_yaw(self):
        """Yaw of the socket's local x axis at the docking pose (mod pi)."""
        return self.socket_yaw + (0.0 if self.socket_x_radial else math.pi / 2)

    def head_axis_wants_x_radial(self, male):
        """Socket orientation that matches the T head grasp; None if the T is not lying."""
        if not male.state.startswith('lying'):
            return None
        pair = self._head_pair(male)
        if pair is None:
            return None
        local = _rotation(male).inv().apply(np.array(pair['closing_axis']))
        gripped_y = abs(local[1]) > abs(local[0])
        return bool(gripped_y)  # gripped y tangential -> socket y tangential, x radial

    def socket_ready(self, female):
        """Opening seen facing up, inside the docking region, yaw within the tolerance."""
        opening = female.opening
        seen = opening.get('status') == 'seen'
        trusted = self.rough_socket and self.socket_placed_up and not seen
        if not (seen and opening.get('up')) and not trusted:
            return False  # an opening seen facing elsewhere is never trusted
        xy_error = np.linalg.norm(np.array(female.position_m[:2]) - SOCKET_TARGET_XY)
        yaw_error = abs((female.yaw_rad - self.socket_target_yaw() + math.pi / 2) % math.pi
                        - math.pi / 2)
        if self.rough_socket:
            # The right arm inserts at the socket's perceived pose (Skills.insert holds the leg
            # vertical over the hole; the socket yaw is not needed), so wherever the left arm
            # put it opening up near the docking spot is accepted (user, 2026-12-12). The yaw
            # check made the T's flipping head estimate send the socket back to the left arm.
            ready = bool(xy_error <= ROUGH_SOCKET_XY_TOLERANCE_M)
            if ready:
                self.socket_pose = (np.array(female.position_m[:2], float), float(female.yaw_rad))
            return ready
        return bool(xy_error <= SOCKET_XY_TOLERANCE_M and yaw_error <= SOCKET_YAW_TOLERANCE_RAD)

    def _socket_grasp(self, female):
        """Select the top-down socket grasp used by both assembly and the grasp test."""
        rotation, origin = _rotation(female), np.array(female.position_m)
        opening = female.opening
        direction = np.array(opening['direction'])
        up = opening.get('status') == 'seen' and opening.get('up')
        pairs = [g for g in female.grasp_faces if g['face_normal_up']]
        if not up:
            pairs = [g for g in pairs if abs(np.dot(g['closing_axis'], direction)) < 0.3]
        if not pairs:
            raise PlanError('no top-down grasp pair on the socket')
        pair = min(pairs, key=lambda g: g['width_m'])
        point = self._vertical_grasp_point('female', rotation, origin, pair['center_m'])
        grasp = ('female', rotation, origin, point, SOCKET_GRASP_PITCH,
                 np.array(pair['closing_axis']))
        return grasp, direction, up

    def _grasp_socket(self, grasp, *destination, **options):
        if not self.socket_top_outline:
            return self.left.grasp(*grasp, *destination, **options)
        part, rotation, origin, point, pitch, closing = grasp
        _, fit, delta_xy = wrist.look_at_socket_outline(self.left, rotation, origin, point)
        if delta_xy is None:
            status = face_vision.top_face_status(fit)
            raise PlanError(f'socket top outline was not confirmed before grasp ({status})')
        if np.linalg.norm(delta_xy) > wrist.TOP_OUTLINE_MAX_SHIFT_M:
            raise PlanError('socket top outline is outside the wrist refinement range')
        self.log(f'left: top_outline_shift_xy_mm {np.round(1000 * delta_xy, 2).tolist()}')
        shift = np.r_[delta_xy, 0.0]
        return self.left.grasp(part, rotation, origin + shift, point + shift, pitch, closing,
                               *destination, use_grasp_servo=False, **options)

    def _record_left_preclose(self):
        _, opening_rad = self.rig.joints('left')
        self.rig.wrist_image('left')
        self.log(f'left: pre-close wrist image, gripper={opening_rad:.4f} rad')

    def run_left_grasp(self):
        """Make one left-arm socket grasp and record two seconds at the lift pose."""
        found, _ = self.perceive()
        female = found.get('female')
        if female is None:
            return Outcome(False, reason='socket not found')
        self.log(f'left: socket estimate {1000 * self.left.reach(self._grasp_point(female)):.2f} mm from joint1')
        try:
            female, look = self.close_look(self.left, female)
            if 'skipped' in look:
                return Outcome(False, reason=f'left wrist view: {look["skipped"]}')
            grasp, _, _ = self._socket_grasp(female)
            self.log('left: starting one socket grasp and lift')
            held = self._grasp_socket(grasp, precheck_path=True, before_close=self._record_left_preclose)
        except PlanError as error:
            return Outcome(False, reason=str(error))
        steps = ['grasp and lift attempted']
        if held is None:
            return Outcome(False, steps, 'grasp not detected after lift')
        started = self.rig.time()
        for sample in range(3):
            remaining = started + sample - self.rig.time()
            if remaining > 0:
                self.rig.step_for(remaining)
            _, gripper_rad = self.rig.joints('left')
            self.rig.wrist_image('left')
            self.log(f'left: lift sample {sample + 1}/3, '
                     f't={self.rig.time() - started:.2f} s, gripper={gripper_rad:.4f} rad')
        steps.append('left-wrist lift observations recorded')
        limits = getattr(self.rig, 'holding_min_rad', None)
        if limits is not None and limits.get('left') is None:
            return Outcome(False, steps, 'lift recorded; left grasp could not be verified')
        return Outcome(True, steps, 'grasp detected; depth and slip require review')

    def socket_step(self, female):
        """One action on the socket; returns a short description."""
        message = self.bring_within_reach(female, self.left, self.right)
        if message:
            return message
        female, _ = self.close_look(self.left, female)
        if self.socket_ready(female):
            self.left.home()
            return 'socket confirmed ready by the wrist camera'
        grasp, direction, up = self._socket_grasp(female)
        opening = female.opening
        # Plan the destination first so the grasp roll keeps its joint5 roll reachable.
        if up:
            axis = [1.0, 0, 0] if self.socket_x_radial else [0, 1.0, 0]
            choices = [(axis, sign * np.array([math.cos(self.socket_yaw),
                                               math.sin(self.socket_yaw), 0.0]))
                       for sign in (1, -1)]
            destination = self.left.aligned_destination(SOCKET_TARGET_XY, choices)
        else:
            outward = None if direction[2] < -0.9 else grasp[1].inv().apply(direction)
            try:
                station, destination = self.spot_with_roll(
                    self.left, TURN_STATION_BEARING_RAD, 'female', grasp,
                    lambda xy: self.left.turned_destination(xy, outward))
            except PlanError:
                if outward is None:
                    raise
                # The opening points back at the arm (about a half turn of joint5):
                # yaw it a quarter first, the turn follows after the next regrasp.
                station = self.free_spot(self.left, TURN_STATION_BEARING_RAD, 'female')
                radial = self.left.arm.radial(station)
                tangent = np.array([-radial[1], radial[0], 0.0])
                choices = [(outward, tangent), (outward, -tangent)]
                held = self._grasp_socket(grasp, self.left.aligned_destination(station, choices))
                if held is None:
                    self.left.home()
                    return 'grasp missed'
                self.left.place_aligned_any(held, station, choices)
                self.left.home()
                return 'turned the socket opening sideways (regrasp to turn)'
        held = self._grasp_socket(grasp, destination)
        if held is None:
            self.left.home()
            return 'grasp missed'
        if up:
            self.left.place_aligned_any(held, SOCKET_TARGET_XY, choices)
            self.left.home()
            return 'placed at the docking pose'
        self.left.place_turned(held, station, outward)
        self.left.home()
        return f'quarter turn ({opening["status"]} opening, dir {np.round(direction, 2)})'

    def close_look(self, arm, block):
        """First-person refinement: wrist camera above the block, silhouette fit.

        Returns (refined block, look record). Keeps the fixed-camera estimate when the
        look pose is unreachable or the fit is poor. For the socket it also reads the rim:
        an upward opening is confirmed (or ruled out) from straight above.
        """
        record = {'arm': arm.side, 'kind': block.kind}
        try:
            image, camera = wrist.look(arm, self._grasp_point(block))
        except PlanError as error:
            record['skipped'] = str(error)
            return block, record
        result = wrist.refine(block.kind, block.state, block.position_m[:2], block.yaw_rad,
                              image, camera, self.mat_z)
        refined = block
        if result is not None:
            shift = np.linalg.norm(np.subtract(result['xy_m'], block.position_m[:2]))
            record.update(iou=round(result['iou'], 3), shift_mm=round(1000 * shift, 1))
            if result['iou'] >= WRIST_MIN_IOU and shift <= WRIST_MAX_SHIFT_M:
                refined = rebuild_block(block, result['xy_m'], result['yaw_rad'], self.mat_z)
        if block.kind == 'female' and refined.state in ('opening_up', 'opening_down'):
            dark = wrist.rim_dark_fraction(image, camera, refined.position_m[:2],
                                           refined.yaw_rad, self.mat_z)
            record['rim_dark'] = None if dark is None else round(dark, 2)
            if getattr(self, 'pose_free_rim', False):
                enclosed = wrist.enclosed_dark_fraction(
                    image, camera, np.r_[refined.position_m[:2], self.mat_z + 0.02])
                record['rim_enclosed'] = None if enclosed is None else round(enclosed, 3)
                if enclosed is not None and enclosed >= ENCLOSED_UP:
                    dark = max(dark or 0.0, RIM_UP_DARK)  # rim seen: up
                elif enclosed is None or enclosed > ENCLOSED_NOT_UP:
                    dark = None  # undecided: keep the fixed-camera opening
            if dark is not None and dark >= RIM_UP_DARK:
                refined = rebuild_block(refined, refined.position_m[:2], refined.yaw_rad,
                                        self.mat_z, state='opening_up')
                refined.opening = dict(refined.opening, status='seen', up=True,
                                       direction=[0.0, 0.0, 1.0], source='wrist')
            elif dark is not None and dark <= RIM_NOT_UP_DARK:
                refined = rebuild_block(refined, refined.position_m[:2], refined.yaw_rad,
                                        self.mat_z, state='opening_down')
                refined.opening = dict(refined.opening, up=False, direction=[0.0, 0.0, -1.0],
                                       status=('seen' if refined.opening.get('status') == 'seen'
                                               and not refined.opening.get('up') else 'hidden'),
                                       source='wrist')
        self.log(f'{arm.side}: wrist look {record}')
        return refined, record

    def rim_covered(self, check):
        """Wrist look straight down at the socket: True if its rim is hidden by a T head.

        None when the look is not possible (then the fixed-camera check stands alone).
        """
        xy, yaw = np.array(check['xy_m']), check['yaw_rad']
        try:
            image, camera = wrist.look(self.right, np.r_[xy, self.mat_z + 0.036])
        except PlanError:
            return None
        dark = wrist.rim_dark_fraction(image, camera, xy, yaw, self.mat_z)
        self.right.home()
        return None if dark is None else bool(dark <= RIM_COVERED_DARK)

    def _grasp_point(self, block):
        """Centre of the block's grasp region (head for the T)."""
        if block.kind == 'male':
            return np.array(block.head_center_m)
        rotation = _rotation(block)
        return block_points('female', rotation, np.array(block.position_m)).mean(axis=0)

    def bring_within_reach(self, block, owner, helper):
        """Drag in or hand over a block the owning arm cannot grasp top-down.

        Returns a step description, or None when the owner can already reach it.
        """
        centre = self._grasp_point(block)
        if owner.reach(centre) <= TOP_DOWN_REACH_M:
            return None
        if self._solo():
            raise NeedsOtherArm(f'{owner.side}: the {block.kind} needs the {helper.side} arm')
        name = 'socket' if block.kind == 'female' else 'T'
        if helper.reach(centre) <= TOP_DOWN_REACH_M:
            block, _ = self.close_look(helper, block)
            rotation, origin = _rotation(block), np.array(block.position_m)
            # The other arm lifts it top-down and sets it down unchanged at the hand-over spot.
            pairs = [g for g in block.grasp_faces if g['face_normal_up']]
            if block.kind == 'male':
                leg = np.array(block.leg_axis)
                pairs = [g for g in pairs if abs(np.dot(g['closing_axis'], leg)) < 0.3] or pairs
            if block.kind == 'male' and block.state == 'leg_up':
                closing = rotation.apply([1, 0, 0])
                point = self._vertical_grasp_point('male', rotation, origin,
                                                   rotation.apply([0, 0, 0.0175]) + origin)
            elif pairs:
                pair = min(pairs, key=lambda g: g['width_m'])
                closing = np.array(pair['closing_axis'])
                point = self._vertical_grasp_point(block.kind, rotation, origin,
                                                   pair['center_m'])
            else:
                raise PlanError(f'no top-down grasp to hand over the {name}')
            # Keep the block's yaw (either way round): map a horizontal axis onto itself.
            axis = next(a for a in ([1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0])
                        if abs(rotation.apply(a)[2]) < 0.5)
            world = rotation.apply(axis)
            world = np.r_[world[:2], 0.0] / np.linalg.norm(world[:2])
            side = np.array([-world[1], world[0], 0.0])
            # Any quarter yaw will do (the owner re-plans); four choices keep a roll in range.
            choices = [(axis, world), (axis, -world), (axis, side), (axis, -side)]
            destination = helper.aligned_destination(HANDOVER_XY[block.kind], choices)
            pitch = SOCKET_GRASP_PITCH if block.kind == 'female' else VERTICAL
            held = helper.grasp(block.kind, rotation, origin, point, pitch, closing,
                                destination)
            if held is None:
                helper.home()
                return f'hand-over grasp of the {name} missed'
            helper.place_aligned_any(held, HANDOVER_XY[block.kind], choices)
            helper.home()
            return f'{helper.side} arm handed the {name} over'
        rotation, origin = _rotation(block), np.array(block.position_m)
        arm = owner if owner.reach(centre) <= helper.reach(centre) else helper
        arm.drag_in(block.kind, rotation, origin)
        arm.home()
        return f'{arm.side} arm dragged the {name} closer'

    def recover(self):
        """After a failed plan: put any held block back down and send both arms home
        (only this thread's arm in a parallel phase)."""
        for arm in (self.left, self.right):
            if self._solo() not in (None, arm.side):
                continue
            if arm is self.right:
                self._held_t = None  # put_back below sets it down where it was picked up
            try:
                arm.put_back()
            except PlanError as error:
                self.log(f'{arm.side}: put-back failed ({error}); opening in place')
                arm.release(arm.arm.pitch_of(arm.current()))
            arm.home()

    def run_socket(self):
        """Left-arm loop until the socket is ready at the docking pose."""
        outcome = Outcome(False)
        for _ in range(MAX_STEPS):
            found, diagnostics = self.perceive()
            female = found.get('female')
            if female is None:
                self.log(f'left: socket not found; seen {sorted(found)}, rejected '
                         f'{[r["reason"] for r in diagnostics["rejected"]]}')
                outcome.steps.append('socket not found')
                continue
            if self.socket_ready(female):
                outcome.success = True
                outcome.steps.append('socket ready')
                return outcome
            male = found.get('male')
            try:
                if male is not None and np.linalg.norm(
                        np.array(male.head_center_m[:2]) - SOCKET_TARGET_XY) < BLOCKING_T_M:
                    if self._solo():
                        raise NeedsOtherArm('left: the T blocks the docking spot')
                    outcome.steps.append('cleared the docking spot: ' + self.male_step(male))
                else:
                    self.socket_placed_up = False
                    outcome.steps.append(self.socket_step(female))
                    self.socket_placed_up = outcome.steps[-1] == 'placed at the docking pose'
            except PlanError as error:
                outcome.steps.append(f'plan failed: {error}')
                self.recover()
            self.log('left: ' + outcome.steps[-1])
        outcome.reason = 'step budget exhausted'
        return outcome

    # ----------------------------------------------------------------------------- T
    def _head_pair(self, male):
        """Head face pair with a horizontal closing axis normal to the leg."""
        leg = np.array(male.leg_axis)
        pairs = [g for g in male.grasp_faces
                 if g['face_normal_up'] and abs(np.dot(g['closing_axis'], leg)) < 0.3]
        return min(pairs, key=lambda g: abs(g['closing_axis'][2])) if pairs else None

    def male_staged(self, male):
        """Lying near the staging spot with the leg pointing away from the right arm."""
        if not male.state.startswith('lying'):
            return False
        head = np.array(male.head_center_m)
        if not STAGING_REACH_M[0] <= self.right.reach(head) <= STAGING_REACH_M[1]:
            return False
        if np.linalg.norm(head[:2] - SOCKET_TARGET_XY) < TARGET_CLEARANCE_M:
            return False
        leg = np.array(male.leg_axis[:2])
        out = self.right.arm.radial(head)
        return float(leg @ out / max(np.linalg.norm(leg), 1e-9)) >= LEG_OUTWARD_MIN_COS

    def male_step(self, male):
        """One action on the T that is not yet staged."""
        message = self.bring_within_reach(male, self.right, self.left)
        if message:
            return message
        male, _ = self.close_look(self.right, male)
        rotation, origin = _rotation(male), np.array(male.position_m)
        staging = self.free_spot(self.right, STAGING_BEARING_RAD, 'male')
        if male.state == 'leg_up':
            closing = rotation.apply([1, 0, 0])
            centre = rotation.apply([0, 0, 0.0175]) + origin
            point = self._vertical_grasp_point('male', rotation, origin, centre)
            held = self.right.grasp('male', rotation, origin, point, VERTICAL, closing,
                                    self.right.turned_destination(staging, None))
            if held is None:
                self.right.home()
                return 'grasp missed'
            self.right.place_turned(held, staging)
            self.right.home()
            return 'laid the inverted T down'
        pair = self._head_pair(male)
        if pair is None:
            raise PlanError('no top-down head grasp')
        point = self._vertical_grasp_point('male', rotation, origin, pair['center_m'])
        if male.state == 'leg_down':
            destination = self.right.turned_destination(staging, None)
        else:
            def leg_outward(xy):
                out = np.r_[self.right.arm.radial(xy), 0.0]
                return self.right.aligned_destination(xy, [([0.0, 0.0, 1.0], out)])
            grasp = ('male', rotation, origin, point, VERTICAL, np.array(pair['closing_axis']))
            try:
                staging, destination = self.spot_with_roll(
                    self.right, STAGING_BEARING_RAD, 'male', grasp, leg_outward)
            except PlanError:
                # A top-down place sets the leg yaw to joint1 + roll, so a leg pointing
                # back at the arm needs about a half turn of joint5: do it as two quarter
                # turns (leg tangential now, outward after the next regrasp).
                tangent = np.r_[-self.right.arm.radial(staging)[1],
                                self.right.arm.radial(staging)[0], 0.0]
                choices = [([0.0, 0.0, 1.0], tangent), ([0.0, 0.0, 1.0], -tangent)]
                destination = self.right.aligned_destination(staging, choices)
                held = self.right.grasp(*grasp, destination)
                if held is None:
                    self.right.home()
                    return 'grasp missed'
                self.right.place_aligned_any(held, staging, choices)
                self.right.home()
                return 'turned the T leg sideways (regrasp to finish)'
        out = np.r_[self.right.arm.radial(staging), 0.0]
        held = self.right.grasp('male', rotation, origin, point, VERTICAL,
                                np.array(pair['closing_axis']), destination)
        if held is None:
            self.right.home()
            return 'grasp missed'
        if male.state == 'leg_down':
            self.right.place_turned(held, staging)
            self.right.home()
            return 'tipped the standing T over'
        self.right.place_aligned_any(held, staging, [([0.0, 0.0, 1.0], out)])
        self.right.home()
        return 'staged the T leg-outward'

    def pregrasp_t(self, male):
        """Right arm: lean-grasp the staged T and hold it at carry height above the staging
        spot (away from the docking spot) until the socket is ready."""
        male, _ = self.close_look(self.right, male)
        rotation, origin = _rotation(male), np.array(male.position_m)
        pair = self._head_pair(male)
        if pair is None:
            raise PlanError('no head grasp for the pre-grasp')
        held, _ = self.right.grasp_lean('male', rotation, origin, np.array(pair['center_m']),
                                        np.array(pair['closing_axis']))
        if held is None:
            self.right.home()
            return 'pre-grasp missed; will grasp when docking'
        self.right.carry_height()
        self._held_t = held
        return 'T held at the staging spot; waiting for the socket'

    def dock_held(self, female):
        """Insert the T already held (pre-grasp) at the socket's perceived pose."""
        held, self._held_t = self._held_t, None
        f_rotation = _rotation(female)
        hole_top = np.array(female.position_m) + f_rotation.apply([0, 0, 0.027])
        self.right.insert(held, hole_top)
        self.right.home()
        return True, 'inserted (pre-grasped T)'

    def dock(self, male, female):
        """Wrist looks at the socket and the T, lean head grasp, tip the leg down, insert."""
        female, look = self.close_look(self.right, female)
        if not self.socket_ready(female):
            self.right.home()
            return False, f'socket not ready on close look ({look})'
        male, _ = self.close_look(self.right, male)
        rotation, origin = _rotation(male), np.array(male.position_m)
        pair = self._head_pair(male)
        if pair is None:
            raise PlanError('no head grasp for docking')
        closing = np.array(pair['closing_axis'])
        held, _ = self.right.grasp_lean('male', rotation, origin, np.array(pair['center_m']),
                                        closing)
        if held is None:
            self.right.home()
            return False, 'lean grasp missed'
        f_rotation = _rotation(female)
        hole_top = np.array(female.position_m) + f_rotation.apply([0, 0, 0.027])
        self.right.insert(held, hole_top)
        self.right.home()
        return True, 'inserted'

    def run_male(self):
        """Right-arm loop; docks only while the socket is ready, verifies the assembly."""
        outcome = Outcome(False)
        for _ in range(MAX_STEPS):
            if getattr(self, '_skip_first_check', False):
                self._skip_first_check = False
                check = {'assembled': False, 'skipped': 'T just staged'}
            else:
                images = self.rig.images()
                if getattr(self, 'rough_socket', False) and self.socket_pose is not None:
                    check_xy, check_yaw = self.socket_pose  # where the socket actually is
                else:
                    check_xy, check_yaw = SOCKET_TARGET_XY, self.socket_target_yaw()
                limit = getattr(self, 'assembled_min_iou', None)
                options = {} if limit is None else {'min_iou': limit}
                check = assembly_check(images, self.cameras, self.config, check_xy, check_yaw,
                                       **options)
            found, _ = self.perceive()
            loose = found.get('male')
            if loose is not None and np.linalg.norm(np.array(loose.head_center_m[:2])
                                                    - SOCKET_TARGET_XY) > 0.03:
                check['assembled'] = False  # the T is seen elsewhere on the mat
            self.log(f'right: assembly check {({k: (round(v, 3) if isinstance(v, float) else v) for k, v in check.items() if k not in ("xy_m", "cameras")})}')
            if check.get('assembled'):
                covered = self.rim_covered(check)
                self.log(f'right: wrist rim check after insertion: {covered}')
                if covered is False:
                    check['assembled'] = False
            if check.get('assembled'):
                outcome.success = True
                outcome.steps.append('assembled (verified: stacked silhouette '
                                     f'IoU {check["iou_assembled"]:.2f} vs socket '
                                     f'{check["iou_socket"]:.2f})')
                return outcome
            male, female = found.get('male'), found.get('female')
            if getattr(self, '_held_t', None) is not None:
                # The T is in the right hand (pre-grasp): dock as soon as the socket is ready.
                if female is None or not self.socket_ready(female):
                    outcome.reason = 'socket not ready'
                    return outcome
                try:
                    _, message = self.dock_held(female)
                except PlanError as error:
                    message = f'plan failed: {error}'
                    self.recover()
                outcome.steps.append(message)
                self.log('right: ' + message)
                continue
            if male is None:
                outcome.steps.append('T not found')
                continue
            head = np.array(male.head_center_m)
            self.log(f'right: T {male.state} head {np.round(head, 3)} leg '
                     f'{np.round(male.leg_axis, 2)} reach {self.right.reach(head):.3f}')
            try:
                if self.male_staged(male):
                    if female is None or not self.socket_ready(female):
                        outcome.reason = 'socket not ready'
                        return outcome
                    _, message = self.dock(male, female)
                    if message.startswith('socket not ready'):
                        outcome.steps.append(message)
                        outcome.reason = 'socket not ready'
                        return outcome
                else:
                    message = self.male_step(male)
            except PlanError as error:
                message = f'plan failed: {error}'
                self.recover()
            outcome.steps.append(message)
            self.log('right: ' + message)
        outcome.reason = 'step budget exhausted'
        return outcome

    # ---------------------------------------------------------------------- parallel
    def _solo(self):
        return getattr(self._phase, 'side', None)

    def parallel_ready(self, found):
        """(True, why) when both arms may act at once on the current layout."""
        female, male = found.get('female'), found.get('male')
        if female is None or male is None:
            return False, 'both blocks not seen'
        f_xy = np.array(female.position_m[:2], float)
        m_xy = np.array(male.head_center_m[:2], float)

        def left_side(xy):
            return self.left.reach(xy) < self.right.reach(xy)

        if not left_side(f_xy):
            return False, 'socket not on the left arm side'
        if left_side(m_xy):
            return False, 'T not on the right arm side'
        gap = float(np.linalg.norm(f_xy - m_xy))
        if gap < PARALLEL_MIN_GAP_M:
            return False, f'blocks {1000 * gap:.0f} mm apart'
        if self.left.reach(self._grasp_point(female)) > TOP_DOWN_REACH_M:
            return False, 'socket out of the left reach'
        if self.right.reach(self._grasp_point(male)) > TOP_DOWN_REACH_M:
            return False, 'T out of the right reach'
        if np.linalg.norm(m_xy - SOCKET_TARGET_XY) < BLOCKING_T_M:
            return False, 'T on the docking spot'
        return True, f'blocks {1000 * gap:.0f} mm apart'

    def prepare_male(self):
        """Right arm: bring the T to the staged pose, then stop (docking waits for the socket)."""
        outcome = Outcome(False)
        for _ in range(MAX_STEPS):
            found, _ = self.perceive()
            male = found.get('male')
            if male is None:
                outcome.steps.append('T not found')
                continue
            if self.male_staged(male):
                outcome.success = True
                outcome.steps.append('T staged')
                if getattr(self, 'pregrasp', False):
                    try:
                        outcome.steps.append(self.pregrasp_t(male))
                    except PlanError as error:
                        outcome.steps.append(f'pre-grasp skipped: {error}')
                        self.recover()
                    self.log('right: ' + outcome.steps[-1])
                else:
                    self.log('right: T staged; waiting for the left arm')
                return outcome
            try:
                message = self.male_step(male)
            except PlanError as error:
                message = f'plan failed: {error}'
                self.recover()
            outcome.steps.append(message)
            self.log('right: ' + message)
        outcome.reason = 'step budget exhausted'
        return outcome

    def _run_parallel_phase(self):
        """Left on the socket and right on the T at once; returns the left Outcome, or None
        when the layout needs the arms one after the other."""
        found, _ = self.perceive()
        ok, why = self.parallel_ready(found)
        self.log(f'parallel: {"both arms at once" if ok else "one arm at a time"} ({why})')
        if not ok:
            return None
        results, finished = {}, {}
        # Both workers start from this perception instead of each computing it again.
        if getattr(self, 'reuse_perception', True):
            self._reuse = {'left': (found, _), 'right': (found, _)}

        def worker(side, task):
            self._phase.side = side
            route = getattr(self.rig, 'acting_as', None)
            try:
                with (route(side) if route else nullcontext()):
                    results[side] = ('done', task())
            except NeedsOtherArm as error:
                results[side] = ('later', str(error))
            except BaseException as error:  # noqa: BLE001 - re-raised after both stop
                results[side] = ('error', error)
                stop = getattr(self.rig, 'stop', None)
                if stop is not None and not isinstance(error, PlanError):
                    try:
                        stop(f'{side} worker failed: {error}')  # halt the other arm too
                    except Exception:  # noqa: BLE001 - already stopping
                        pass
            finally:
                finished[side] = time.monotonic()
                self._phase.side = None

        threads = [threading.Thread(target=worker, args=('left', self.run_socket), daemon=True),
                   threading.Thread(target=worker, args=('right', self.prepare_male),
                                    daemon=True)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
        for side in ('left', 'right'):
            if results[side][0] == 'error':
                raise results[side][1]
        for side in ('left', 'right'):
            if results[side][0] == 'later':
                self.log(f'parallel: {results[side][1]}; finishing one arm at a time')
        left = results['left'][1] if results['left'][0] == 'done' else self.run_socket()
        self._reuse = {}
        last = getattr(self, '_last_perception', {}).get('left')
        if (getattr(self, 'reuse_perception', True)
                and results['left'][0] == 'done' and results['right'][0] == 'done' and left.success
                and results['right'][1].success and last is not None
                and finished.get('right', math.inf) <= last[2]):
            # The left arm's final look (socket ready) came after the T was staged: the right
            # arm docks from it, and the T just staged needs no assembly check first.
            self._reuse = {'main': last[:2]}
            self._skip_first_check = True
        return left

    def run(self):
        """Socket first, then the T; a socket knocked out of place is fixed and retried.

        With `parallel`, the first round runs the socket and the T preparation at once when
        the layout allows it; docking always waits for the socket."""
        right = Outcome(False, reason='socket failed')
        first = self._run_parallel_phase() if getattr(self, 'parallel', False) else None
        for _ in range(MAX_ROUNDS):
            left, first = (first, None) if first is not None else (self.run_socket(), None)
            if not left.success:
                return left, right
            right = self.run_male()
            if right.success or right.reason != 'socket not ready':
                return left, right
            self.log('socket left the docking pose; fixing it and retrying')
        return left, right
