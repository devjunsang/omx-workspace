"""Grasp, place, turn and insert primitives for one arm, planned from block estimates.

Conventions: World frame (m), mat top at z = mat_z. The gripper frame G has columns
(approach, closing, approach x closing) at the fingertip-pad midpoint (`kinematics`).
A held block is described by its rotation and origin in G, fixed at the grasp.
"""
from contextlib import nullcontext
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .kinematics import Arm
from .parts import GROUPS
from .twin_rig import GRIPPER_CLOSE, GRIPPER_OPEN

APPROACH_LIFT_M = 0.06
# Grasp servo at grasp height (open fingers around the block, wrist camera feedback).
SERVO_STEPS = 8
SERVO_DONE_PX = 4.0  # a clipped close view moves less than the block: judge in pixels
SERVO_GAIN = 0.5
SERVO_YAW = False
SERVO_PITCH_DEG = 10.0  # the reference view holds near the demonstrations' pitch
SERVO_DONE_RAD = math.radians(1.5)
SERVO_STEP_M = 0.006  # per step; the open fingers clear the block by ~8 mm a side
SERVO_STEP_RAD = math.radians(10)
MIDPOINT_MIN_IOU = 0.85
MIDPOINT_DONE_M = 0.002
MIDPOINT_MAX_MOVES = 2
GRASP_ROTATION_WAYPOINT_RAD = math.radians(15)
# One-shot view correction (hardware): one look, one straight move along the closing axis.
# The wrist view clips the block's top, so its vertical image centre is not trusted.
ONE_SHOT_DEADBAND_PX = 15.0
ONE_SHOT_MAX_M = 0.010
CARRY_HEIGHT_M = 0.09
FINGER_CLEARANCE_M = 0.002
# Measured gripper value above this (robot frame) means something is between the fingers.
HOLDING_MIN_GRIPPER = -0.15
VERTICAL = math.pi / 2
# Top-down grasps reach about 0.28 m from joint1 on the twin; farther blocks are dragged in.
TOP_DOWN_REACH_M = 0.265
# joint5 stays this far inside its envelope, so the roll a later step needs is reachable.
ROLL_MARGIN_RAD = 0.25
# Aligned places must land within 4 deg: a clamped joint5 roll that only gets within
# ~15 deg skews the later lean grasp and the leg then misses the square hole by ~45 deg.
ALIGN_MIN_COS = math.cos(math.radians(4.0))
PRECISE_ITERATIONS = 4
PRECISE_TOLERANCE_RAD = 0.002
PRECISE_STEP_S = 0.3
DRAG_TO_RADIUS_M = 0.21
# The servos stop about this far short of a target (static friction / deadband), on the
# side they come from. Adding it along the motion lets a move end on target instead of
# needing a visible correction nudge. SIM_ONLY (measured in the twin), UNVERIFIED on hardware.
FRICTION_COMP_RAD = 0.015
PRECISE_BLOCKED_RAD = 0.0005  # a correction moving the joints less than this is blocked
ENTRY_ABOVE_M = 0.003  # insert: stop and align this far above the rim, then go in slowly
ENTRY_SPEED_M_S = 0.01  # insert: average speed into the hole
STRAIGHT_WAYPOINT_M = 0.003  # Cartesian waypoint spacing of straight moves
STRAIGHT_SPEED_M_S = 0.06  # average tool speed of straight moves (SIM_ONLY pacing)


@dataclass
class Held:
    """A block in the gripper: its rotation and origin in the gripper frame."""

    part: str
    rotation: Rotation
    origin: np.ndarray


class PlanError(RuntimeError):
    """No reachable, collision-free arm pose for a requested primitive."""


def frame_matrix(arm, q):
    """Tool point and gripper-frame matrix for sim joints q."""
    tool, a, c = arm.frame(q)
    return tool, np.column_stack([a, c, np.cross(a, c)])


def block_points(part, rotation, origin):
    """World vertices of a part pose."""
    return np.vstack([rotation.apply(g / 1000.0) + origin for g in GROUPS[part]])


class Skills:
    """Primitives of one arm on a rig (`TwinRig` or a future approved hardware rig)."""

    def __init__(self, rig, side, mat_z, log=print):
        self.rig, self.side, self.mat_z, self.log = rig, side, mat_z, log
        self.arm = Arm(rig.sim, side, rig.to_sim, rig.to_robot)
        self.open_rad = getattr(rig, 'gripper_open_rad', GRIPPER_OPEN)
        self.offset = 0 if side == 'left' else 6
        self.seed = None
        self.grasped_at = None
        self.close_rad = getattr(rig, 'gripper_close_rad', {}).get(side, GRIPPER_CLOSE)
        # Gravity feedforward through the servo's position gain: a P servo holding a
        # load torque stops short by torque / kp. Gains come from the twin's motor model
        # (configs/scene.json motor_servo, UNVERIFIED on hardware).
        servo = rig.config.get('motor_servo') or {}
        gains = servo.get('kp_nm_per_rad')
        self.kp = None if gains is None else np.asarray(gains[:5], float)

    def feedforward(self, q):
        """Command offset (rad) cancelling the steady gravity sag at sim joints q."""
        if self.kp is None:
            return np.zeros(5)
        return self.arm.gravity_torque(q) / self.kp

    # ----------------------------------------------------------------- joint helpers
    def _robot(self, q_sim):
        full = np.zeros(12)
        full[self.offset:self.offset + 5] = q_sim
        return self.rig.to_robot(full)[self.offset:self.offset + 5]

    def _sim(self, q_robot):
        full = np.zeros(12)
        full[self.offset:self.offset + 5] = q_robot
        return self.rig.to_sim(full)[self.offset:self.offset + 5]

    def current(self):
        """Current sim joints (5) of this arm."""
        return self._sim(self.rig.joints(self.side)[0])

    def solve(self, point, pitch, closing=None, roll_near=None, clearance=True, signed=True):
        """IK with a gripper-above-mat check; raises PlanError when infeasible.

        `closing` is signed by default: the fingers' +y axis follows it, so a held block
        keeps its planned orientation. Pass signed=False only before grasping.
        """
        near = self.current()[4] if roll_near is None else roll_near
        q = self.arm.inverse(point, pitch, closing, seed=self.seed, roll_near=near,
                             signed=signed)
        if q is None:
            raise PlanError(f'{self.side}: unreachable tool pose {np.round(point, 3)} '
                            f'pitch {math.degrees(pitch):.0f} deg')
        if clearance:
            low = self.arm.gripper_points(q)[:, 2].min()
            if low < self.mat_z + FINGER_CLEARANCE_M:
                raise PlanError(f'{self.side}: gripper {1000 * (low - self.mat_z):.1f} mm '
                                f'above the mat at {np.round(point, 3)} pitch '
                                f'{math.degrees(pitch):.0f} deg')
        return q

    def go(self, q, duration=None, precise=False):
        """Move this arm to sim joints q; `precise` re-commands until the encoders agree.

        The servos stop short under gravity and friction (several mm at the tool). The
        correction only uses measured joint positions, so it applies to hardware as well.
        """
        start = self.current()
        command = np.asarray(q, float) + self.feedforward(q) + self._friction(start, q, q)
        self.rig.move({self.side: self._robot(command)}, duration)
        if precise:
            self._correct(q, command)
        self.seed = q

    def _correct(self, q, command):
        """Re-command by the measured joint error until the encoders agree with q."""
        iterations = getattr(self.rig, 'precise_iterations', PRECISE_ITERATIONS)
        tolerance = getattr(self.rig, 'precise_tolerance_rad', PRECISE_TOLERANCE_RAD)
        if not isinstance(iterations, int) or not isinstance(tolerance, float):
            iterations, tolerance = PRECISE_ITERATIONS, PRECISE_TOLERANCE_RAD  # mocked rig
        for _ in range(iterations):
            before = self.current()
            error = q - before
            if np.max(np.abs(error)) < tolerance:
                break
            command = command + error
            step_s = getattr(self.rig, 'precise_step_s', PRECISE_STEP_S)
            step_s = step_s if isinstance(step_s, float) else PRECISE_STEP_S
            self.rig.move({self.side: self._robot(command)}, step_s)
            if np.max(np.abs(self.current() - before)) < PRECISE_BLOCKED_RAD:
                break  # held by contact (e.g. a bottomed-out leg): do not push further

    @staticmethod
    def _friction(start, end, q):
        """Friction compensation at waypoint q of a move start -> end.

        Points along each joint's net motion and grows with the distance already
        covered (full after FRICTION_COMP_RAD), so it adds no step to the command.
        """
        direction = np.sign(np.asarray(end) - np.asarray(start))
        covered = np.abs(np.asarray(q) - np.asarray(start))
        return direction * np.minimum(covered, FRICTION_COMP_RAD)

    def go_path(self, qs, duration=None, precise=False):
        """Move through sim joint waypoints in one continuous motion (no stops)."""
        start = self.current()
        commands = [np.asarray(q, float) + self.feedforward(q) + self._friction(start, qs[-1], q)
                    for q in qs]
        self.rig.move_path(self.side, [self._robot(c) for c in commands], duration)
        if precise:
            self._correct(qs[-1], commands[-1])
        self.seed = qs[-1]

    def straight(self, start_point, end_point, pitch, closing, roll, steps=4,
                 duration=0.8, precise=True):
        """Move the tool along a straight segment at constant pitch and roll.

        Waypoints every STRAIGHT_WAYPOINT_M are followed in one continuous motion, at
        most STRAIGHT_SPEED_M_S on average; only the end point is corrected.
        """
        distance = float(np.linalg.norm(np.subtract(end_point, start_point)))
        qs = self._straight_ik(start_point, end_point, pitch, closing, roll, steps)
        self.go_path(qs, max(duration, distance / STRAIGHT_SPEED_M_S), precise)

    def _straight_ik(self, start, end, pitch, closing, roll, steps, *, clearance=False):
        span = end - start
        count = max(steps, int(math.ceil(np.linalg.norm(span) / STRAIGHT_WAYPOINT_M)))
        qs = []
        for k in range(1, count + 1):
            q = self.solve(start + span * k / count, pitch, closing, roll, clearance=clearance)
            self.seed = q
            qs.append(q)
        return qs

    def home(self):
        """Return to the demonstrations' resting pose."""
        from .twin_rig import HOME
        self.rig.move({self.side: HOME[self.side]})
        self.seed = None

    def holding(self):
        """True if the measured gripper says the fingers are stopped by an object."""
        limits = getattr(self.rig, 'holding_min_rad', None)
        threshold = HOLDING_MIN_GRIPPER if limits is None else limits.get(self.side)
        if threshold is None:
            return True  # not measurable on this gripper (see real_rig.HOLDING_MIN_RAD)
        return self.rig.joints(self.side)[1] > threshold

    # ----------------------------------------------------------------------- grasping
    def servo_grasp(self, part, rotation, origin, point, pitch, closing, q):
        """Feedback at grasp height with open fingers: move until the wrist view of the block
        matches the demonstrations' grasp view (rig.grasp_view_reference, real rig only: the
        twin's wrist camera does not match the real one).

        Pure image comparison on the same camera, so a wrong camera mount does not matter;
        the camera model only gives the direction and size of each correction step.
        Returns the corrected (point, origin, rotation, closing, q) in the arm model frame.
        """
        from . import wrist
        reference = getattr(self.rig, 'grasp_view_reference', {}).get((self.side, part))
        if reference is None:
            return point, origin, rotation, closing, q
        for step in range(SERVO_STEPS):
            try:
                self.rig.step_for(0.2)
                image = wrist.undistort(self.rig.wrist_image(self.side), self.rig.config,
                                        self.side)
                camera = wrist.wrist_camera(self.rig.config, self.side, self.arm,
                                            self.current())
            except Exception as error:  # noqa: BLE001 - a failed look keeps the plan
                self.log(f'{self.side}: grasp servo look failed ({error})')
                break
            blob = wrist.block_blob(image)
            if blob is None:
                self.log(f'{self.side}: grasp servo: block not in view (kept)')
                break
            cx, cy, angle, area = blob
            error_px = np.array([cx - reference['cx'], cy - reference['cy']])
            error_angle = math.radians((angle - reference['angle'] + 45) % 90 - 45)
            jac, gain = wrist.pixel_jacobian(camera, origin, closing)
            # Moving the fingers by m makes the block appear to move by -jac @ m.
            try:
                move = np.linalg.solve(jac, error_px)
            except np.linalg.LinAlgError:
                self.log(f'{self.side}: grasp servo: singular pixel Jacobian (kept)')
                break
            if not np.all(np.isfinite(move)):
                self.log(f'{self.side}: grasp servo: invalid pixel correction (kept)')
                break
            # Yaw from a 2D edge in this close, perspective view proved ambiguous in the twin
            # (the view matched while the block was 20-27 deg off): position only for now.
            turn_by = (error_angle / gain if SERVO_YAW and abs(gain) > 0.2 else 0.0)
            record = (f'step {step}: px {error_px[0]:+.0f}/{error_px[1]:+.0f} angle '
                      f'{math.degrees(error_angle):+.1f} deg area {area / reference["area"]:.2f}'
                      f' -> move {1000 * move[0]:+.1f}/{1000 * move[1]:+.1f} mm'
                      f' turn {math.degrees(turn_by):+.1f} deg')
            if np.hypot(*error_px) < SERVO_DONE_PX and abs(turn_by) < SERVO_DONE_RAD:
                self.log(f'{self.side}: grasp servo {record} (aligned)')
                break
            if not 0.5 < area / reference['area'] < 2.0:
                self.log(f'{self.side}: grasp servo {record} (view unlike the demos, kept)')
                break
            self.log(f'{self.side}: grasp servo {record}')
            move = SERVO_GAIN * move * min(1.0, SERVO_STEP_M / max(np.hypot(*move), 1e-9))
            turn_by = float(np.clip(SERVO_GAIN * turn_by, -SERVO_STEP_RAD, SERVO_STEP_RAD))
            turn = Rotation.from_rotvec([0, 0, turn_by])
            # The fingers go to the block: in the model frame the block is `move` away
            # and turned by -turn_by relative to the fingers' new closing axis.
            shift = np.r_[move, 0.0]
            next_point = point + shift
            next_closing = turn.apply(closing)
            try:
                next_q = self.solve(next_point, pitch, next_closing, q[4] + turn_by)
            except PlanError as error:
                self.log(f'{self.side}: grasp servo stopped ({error})')
                break
            self.go(next_q, precise=True)
            point, origin = next_point, origin + shift
            closing, rotation, q = next_closing, turn * rotation, next_q
        return point, origin, rotation, closing, q

    def _reach_further(self, part, point, closing):
        """Shift the grasp point away from this arm's base, across the closing axis, by the
        rig's `grasp_reach_extra_m[(side, part)]` (hardware only; the block stays put)."""
        point = np.asarray(point, float)
        extras = getattr(self.rig, 'grasp_reach_extra_m', None)
        if not isinstance(extras, dict):
            return point
        extra = extras.get((self.side, part), 0.0)
        if not extra:
            return point
        axis = np.asarray(closing, float)[:2]
        axis = axis / max(np.linalg.norm(axis), 1e-9)
        radial = self.arm.radial(point)
        across = radial - (radial @ axis) * axis
        if np.linalg.norm(across) < 0.5:  # the closing axis is almost radial: fingers centre it
            self.log(f'{self.side}: reach extra skipped (closing axis nearly radial)')
            return point
        shift = np.r_[across / np.linalg.norm(across) * extra, 0.0]
        self.log(f'{self.side}: grasp point {1000 * extra:+.0f} mm further from the base')
        return point + shift

    def one_shot_view_correction(self, part, origin, point, pitch, closing, q):
        """Look once at grasp height (fingers open) and move once along the closing axis so
        the block's image x matches the demos' pre-close view. Keeps the plan when unsure."""
        from . import wrist
        reference = getattr(self.rig, 'grasp_view_reference', {}).get((self.side, part))
        if reference is None:
            return point, origin, q
        try:
            self.rig.step_for(0.2)
            image = wrist.undistort(self.rig.wrist_image(self.side), self.rig.config, self.side)
            camera = wrist.wrist_camera(self.rig.config, self.side, self.arm, self.current())
        except Exception as error:  # noqa: BLE001 - a failed look keeps the plan
            self.log(f'{self.side}: view correction look failed ({error}); kept')
            return point, origin, q
        blob = wrist.block_blob(image)
        if blob is None:
            self.log(f'{self.side}: view correction: block not in view; kept')
            return point, origin, q
        cx, _, _, area = blob
        error_px = cx - reference['cx']
        if not 0.5 < area / reference['area'] < 2.0:
            self.log(f'{self.side}: view correction: px {error_px:+.0f}, area '
                     f'{area / reference["area"]:.2f} unlike the demos; kept')
            return point, origin, q
        if abs(error_px) <= ONE_SHOT_DEADBAND_PX:
            self.log(f'{self.side}: view correction: px {error_px:+.0f} within '
                     f'{ONE_SHOT_DEADBAND_PX:.0f}; no move')
            return point, origin, q
        axis = np.r_[np.asarray(closing, float)[:2], 0.0]
        axis /= np.linalg.norm(axis)
        jac, _ = wrist.pixel_jacobian(camera, origin, closing)
        px_per_m = float(jac[0] @ axis[:2])
        if abs(px_per_m) < 100.0:  # the closing axis barely moves the image x
            self.log(f'{self.side}: view correction: image x insensitive to the closing axis; kept')
            return point, origin, q
        # Moving the fingers by m makes the block appear to move by -jac @ m.
        along = float(np.clip(error_px / px_per_m, -ONE_SHOT_MAX_M, ONE_SHOT_MAX_M))
        shift = along * axis
        try:
            next_q = self.solve(point + shift, pitch, closing, q[4])
            seed = self.seed
            try:
                self._straight_ik(point, point + shift, pitch, closing, q[4], 3, clearance=True)
            finally:
                self.seed = seed
        except PlanError as error:
            self.log(f'{self.side}: view correction: px {error_px:+.0f}, move unreachable '
                     f'({error}); kept')
            return point, origin, q
        self.log(f'{self.side}: view correction: px {error_px:+.0f} -> move '
                 f'{1000 * along:+.1f} mm along the closing axis')
        self.straight(point, point + shift, pitch, closing, q[4])
        return point + shift, origin + shift, next_q

    def _center_on_gripper_reference(self, part, rotation, origin, point, pre, pitch,
                                     closing, q, reference):
        from . import wrist

        fitted_origin = origin
        for step in range(MIDPOINT_MAX_MOVES + 1):
            image = wrist.undistort(self.rig.wrist_image(self.side), self.rig.config, self.side)
            camera = wrist.wrist_camera(self.rig.config, self.side, self.arm, self.current())
            fit = wrist.grasp_midpoint_error(part, rotation, origin, point, closing,
                                            image, camera, reference)
            if fit is None or fit['iou'] < MIDPOINT_MIN_IOU:
                if step:
                    raise PlanError(f'{self.side}: could not confirm alignment after wrist correction')
                self.log(f'{self.side}: gripper midpoint: block fit insufficient; keeping planned grasp')
                break
            error = fit['error_xy_m']
            fitted_origin = np.r_[fit['origin_xy_m'], origin[2]]
            distance = np.linalg.norm(error)
            self.log(f'{self.side}: gripper midpoint error_xy_mm {np.round(error * 1000, 2).tolist()}, '
                     f'fit IoU {fit["iou"]:.3f}')
            if distance <= MIDPOINT_DONE_M:
                break
            if step == MIDPOINT_MAX_MOVES:
                raise PlanError(f'{self.side}: grasp remains off the saved gripper midpoint')
            shift = np.r_[error * min(1.0, SERVO_STEP_M / distance), 0.0]
            next_point, next_pre = point + shift, pre + shift
            next_q = self.solve(next_point, pitch, closing, q[4])
            seed = self.seed
            try:
                self._straight_ik(point, pre, pitch, closing, q[4], 4, clearance=True)
                self._straight_ik(pre, next_pre, pitch, closing, q[4], 4, clearance=True)
                self._straight_ik(next_pre, next_point, pitch, closing, next_q[4], 4, clearance=True)
            finally:
                self.seed = seed
            self.straight(point, pre, pitch, closing, q[4])
            self.straight(pre, next_pre, pitch, closing, q[4])
            self.straight(next_pre, next_point, pitch, closing, next_q[4])
            point, pre, q = next_point, next_pre, next_q
        return point, fitted_origin, q

    def _approach_grasp_orientation_first(self, pre, pitch, closing, roll):
        """Finish turning the gripper above its current XY, then translate at that orientation."""
        current = self.current()
        start, frame = frame_matrix(self.arm, current)
        start_pitch = self.arm.pitch_of(current)
        current_closing = frame[:, 1]
        start_yaw = math.atan2(current_closing[1], current_closing[0])
        target_yaw = math.atan2(closing[1], closing[0])
        yaw_delta = (target_yaw - start_yaw + math.pi) % (2 * math.pi) - math.pi
        pitch_delta = pitch - start_pitch
        steps = max(1, math.ceil(max(abs(yaw_delta), abs(pitch_delta)) / GRASP_ROTATION_WAYPOINT_RAD))
        rotation_point = np.r_[start[:2], max(start[2], pre[2])]

        seed = self.seed
        try:
            self.seed = current
            raised = []
            if rotation_point[2] > start[2]:
                raised = self._straight_ik(start, rotation_point, start_pitch, current_closing,
                                           current[4], 4, clearance=True)
            turns = []
            near = current[4] if not raised else raised[-1][4]
            for step in range(1, steps + 1):
                fraction = step / steps
                yaw = start_yaw + yaw_delta * fraction
                direction = closing if step == steps else np.array([math.cos(yaw), math.sin(yaw), 0.0])
                q = self.solve(rotation_point, start_pitch + pitch_delta * fraction, direction,
                               roll if step == steps else near)
                turns.append(q)
                self.seed, near = q, q[4]
            transfer = self._straight_ik(rotation_point, pre, pitch, closing, near, 4, clearance=True)
        finally:
            self.seed = seed

        if raised:
            self.go_path(raised, max(0.8, (rotation_point[2] - start[2]) / STRAIGHT_SPEED_M_S),
                         precise=True)
        self.log(f'{self.side}: aligning gripper orientation before position')
        self.go_path(turns, precise=True)
        self.go_path(transfer, max(0.8, np.linalg.norm(pre - rotation_point) / STRAIGHT_SPEED_M_S),
                     precise=True)

    def grasp(self, part, rotation, origin, point, pitch, closing, destination=None, *,
              use_grasp_servo=True, precheck_path=False, open_rad=None, before_close=None):
        """Open, approach, close on a block and lift; returns Held or None if empty.

        `destination(held, near) -> roll` lets the grasp pick the finger sign whose later
        joint5 roll stays reachable with the least rotation (see `choose_roll`).
        """
        point = self._reach_further(part, point, closing)
        roll_near = self.choose_roll(part, rotation, origin, point, pitch, closing,
                                     destination)
        q = self.solve(point, pitch, closing, roll_near, signed=False)
        _, g = frame_matrix(self.arm, q)
        closing = g[:, 1].copy()  # the finger axis actually used, with its sign
        back = -g[:, 0] * APPROACH_LIFT_M if pitch < math.radians(70) else 0
        pre = point + np.array([0, 0, APPROACH_LIFT_M]) + back
        approach_q = self.solve(pre, pitch, closing, q[4]) if precheck_path else None
        if precheck_path:
            lift = point + np.array([0, 0, APPROACH_LIFT_M])
            seed = self.seed
            try:
                self.seed = approach_q
                self._straight_ik(pre, point, pitch, closing, q[4], 4, clearance=True)
                self._straight_ik(point, lift, pitch, closing, q[4], 3, clearance=True)
            finally:
                self.seed = seed
        midpoint_refs = getattr(self.rig, 'grasp_midpoint_reference', None)
        midpoint = midpoint_refs.get((self.side, part)) if midpoint_refs is not None else None
        opening = getattr(self.rig, 'grasp_opening_rad', {}).get((self.side, part), self.open_rad)
        if midpoint is not None:
            opening = midpoint['grasp_opening_rad']
        self.rig.gripper(self.side, opening if open_rad is None else open_rad, 0.3)
        if midpoint is not None or getattr(self.rig, 'orientation_first_approach', False):
            self._approach_grasp_orientation_first(pre, pitch, closing, q[4])
        else:
            self.go(approach_q if approach_q is not None else self.solve(pre, pitch, closing, q[4]))
        self.straight(pre, point, pitch, closing, q[4])
        reference = None
        if use_grasp_servo and midpoint is None:
            reference = getattr(self.rig, 'grasp_view_reference', {}).get((self.side, part))
        if midpoint is not None:
            point, origin, q = self._center_on_gripper_reference(part, rotation, origin, point, pre,
                                                                  pitch, closing, q, midpoint)
        elif reference and abs(math.degrees(pitch) - reference['pitch_deg']) > SERVO_PITCH_DEG:
            self.log(f'{self.side}: grasp servo skipped: pitch {math.degrees(pitch):.0f} deg vs '
                     f'reference {reference["pitch_deg"]:.0f} +- {SERVO_PITCH_DEG:.0f}')
        elif reference and getattr(self.rig, 'one_shot_view_correction', False):
            point, origin, q = self.one_shot_view_correction(
                part, np.asarray(origin, float), point, pitch, closing, q)
        elif reference:
            point, origin, rotation, closing, q = self.servo_grasp(
                part, rotation, np.asarray(origin, float), point, pitch, closing, q)
        if before_close is not None:
            before_close()
        self.rig.gripper(self.side, self.close_rad, 0.6)
        self.grasped_at = (point.copy(), pitch, np.asarray(closing, float), q[4])
        # Block in the gripper from the measured arm pose. The fingers centre the gripped
        # faces and square them to the closing axis, so remove those components.
        tool, g = frame_matrix(self.arm, self.current())
        in_hand = Rotation.from_matrix(g.T) * rotation
        axis = g.T @ np.asarray(closing, float)
        axis = axis * np.sign(axis[1])
        axis = axis / np.linalg.norm(axis)
        if axis[1] > 1 - 1e-9:
            square = Rotation.identity()
        else:
            square = Rotation.from_rotvec(np.cross(axis, [0, 1, 0]) / np.linalg.norm(
                np.cross(axis, [0, 1, 0])) * math.acos(np.clip(axis[1], -1, 1)))
        centre = g.T @ (point - tool)
        centre_on_axis = np.array([0, centre[1], 0])
        relative = g.T @ (origin - tool) - centre
        held = Held(part, square * in_hand, square.apply(relative) + centre - centre_on_axis)
        lift = point + np.array([0, 0, APPROACH_LIFT_M])
        self.straight(point, lift, pitch, closing, q[4], steps=3, duration=0.7)
        if not self.holding():
            self.log(f'{self.side}: grasp missed (gripper closed on nothing)')
            return None
        return held

    def put_back(self):
        """After a failed plan: set a held block down where it was picked up, then open."""
        if not self.holding() or self.grasped_at is None:
            self.rig.gripper(self.side, self.open_rad, 0.3)
            return
        point, pitch, closing, roll = self.grasped_at
        above = point + np.array([0, 0, APPROACH_LIFT_M])
        try:
            self.go(self.solve(above, pitch, closing, roll, clearance=False))
            self.straight(above, point + np.array([0, 0, 0.002]), pitch, closing, roll)
        finally:
            self.release(pitch)

    def release(self, pitch, retreat=0.05):
        """Open the gripper and back away along the approach axis, then up."""
        q = self.current()
        tool, g = frame_matrix(self.arm, q)
        self.rig.gripper(self.side, self.open_rad, 0.4)
        away = tool - g[:, 0] * retreat + np.array([0, 0, 0.03])
        try:
            self.go(self.solve(away, pitch, g[:, 1], q[4], clearance=False))
        except PlanError:
            self.go(self.solve(tool + np.array([0, 0, 0.05]), pitch, g[:, 1], q[4],
                               clearance=False))

    # ------------------------------------------------------------------------ placing
    def _pose_in_world(self, held, tool, g):
        rotation = Rotation.from_matrix(g) * held.rotation
        return rotation, tool + g @ held.origin

    def _tool_for(self, held, q, xy, z_lowest):
        """Tool point putting the held block's centroid at xy and its lowest point at z."""
        tool, g = frame_matrix(self.arm, q)
        rotation, origin = self._pose_in_world(held, tool, g)
        points = block_points(held.part, rotation, origin)
        centre = points.mean(axis=0)
        shift = np.array([xy[0] - centre[0], xy[1] - centre[1], z_lowest - points[:, 2].min()])
        return tool + shift

    def place(self, held, xy, pitch, closing, roll_near, drop=0.002):
        """Carry the held block over xy and set it down with the given gripper pose."""
        # Fixed point iteration: the tool point and the orientation interact through IK.
        point = np.array([xy[0], xy[1], self.mat_z + 0.05])
        for _ in range(4):
            q = self.solve(point, pitch, closing, roll_near, clearance=False)
            point = self._tool_for(held, q, xy, self.mat_z + drop)
        q = self.solve(point, pitch, closing, roll_near)
        above = point + np.array([0, 0, CARRY_HEIGHT_M - (point[2] - self.mat_z)])
        self.go(self.solve(above, pitch, closing, q[4], clearance=False))
        self.straight(above, point, pitch, closing, q[4], steps=4, duration=1.0)
        self.release(pitch)

    def carry_height(self):
        """Lift the tool to the carry height keeping pitch and roll."""
        q = self.current()
        tool, g = frame_matrix(self.arm, q)
        pitch = self.arm.pitch_of(q)
        target = np.r_[tool[:2], self.mat_z + CARRY_HEIGHT_M]
        self.go(self.solve(target, pitch, g[:, 1], q[4], clearance=False))

    def roll_mapping(self, held, xy, pitch, local_dir, world_dir, near=None):
        """(cos, closing, roll) of the joint5 roll at xy turning a block axis onto world_dir.

        Among equally good rolls (symmetric blocks) the one nearest `near` is returned;
        rolls within ROLL_MARGIN_RAD of the joint5 envelope are not used.
        """
        q = self.arm.inverse(np.r_[xy, self.mat_z + 0.05], pitch, seed=self.seed)
        if q is None:
            raise PlanError(f'{self.side}: no pose above {np.round(xy, 3)}')
        low, high = self.arm.limits[4] + np.array([ROLL_MARGIN_RAD, -ROLL_MARGIN_RAD])

        def evaluate(roll):
            q[4] = roll
            tool, g = frame_matrix(self.arm, q)
            rotation, _ = self._pose_in_world(held, tool, g)
            v = rotation.apply(local_dir)
            if abs(world_dir[2]) < 1e-6:
                v = np.r_[v[:2], 0.0] / max(np.linalg.norm(v[:2]), 1e-9)
            return float(v @ world_dir), g[:, 1].copy(), float(roll)

        coarse = [evaluate(r) for r in np.linspace(low, high, 145)]
        # Local maxima of the coarse sweep, each refined by golden-section search.
        peaks = []
        for i, item in enumerate(coarse):
            left = coarse[i - 1][0] if i > 0 else -np.inf
            right = coarse[i + 1][0] if i + 1 < len(coarse) else -np.inf
            if item[0] >= left and item[0] >= right:
                a, b = max(low, item[2] - 0.05), min(high, item[2] + 0.05)
                ratio = (math.sqrt(5) - 1) / 2
                for _ in range(30):
                    c, d = b - ratio * (b - a), a + ratio * (b - a)
                    if evaluate(c)[0] >= evaluate(d)[0]:
                        b = d
                    else:
                        a = c
                peaks.append(evaluate((a + b) / 2))
        top = max(score for score, _, _ in peaks)
        good = [item for item in peaks if item[0] >= top - 1e-4]
        if near is None:
            return max(good, key=lambda item: item[0])
        return min(good, key=lambda item: abs(item[2] - near))

    def predicted_held(self, part, rotation, origin, q):
        """Block-in-gripper transform if the block were grasped at sim joints q."""
        tool, g = frame_matrix(self.arm, q)
        return Held(part, Rotation.from_matrix(g.T) * rotation, g.T @ (origin - tool))

    def aligned_destination(self, xy, choices):
        """Destination for a top-down place turning (local_dir -> world_dir) for any choice.

        Returns a function(held, near) -> roll at the destination, or None if infeasible.
        """
        def roll(held, near):
            options = [self.roll_mapping(held, xy, VERTICAL, np.asarray(local_dir),
                                         np.asarray(world_dir), near)
                       for local_dir, world_dir in choices]
            top = max(score for score, _, _ in options)
            good = [value for score, _, value in options
                    if score >= ALIGN_MIN_COS and score >= top - 1e-3]
            return min(good, key=lambda value: abs(value - near)) if good else None
        return roll

    def turned_destination(self, xy, outward_local):
        """Destination for `place_turned` (top-down roll before tipping)."""
        def roll(held, near):
            if outward_local is None:
                return near  # either finger sign works for the turn
            out = np.r_[self.arm.radial(xy), 0.0]
            score, _, value = self.roll_mapping(held, xy, VERTICAL, outward_local, out, near)
            return value if score >= ALIGN_MIN_COS else None
        return roll

    def choose_roll(self, part, rotation, origin, point, pitch, closing, destination):
        """Grasp roll (either finger sign) keeping the destination roll reachable.

        Minimises |grasp roll - current| + |destination roll - grasp roll| with both
        inside the joint5 envelope (minus ROLL_MARGIN_RAD).
        """
        current = self.current()[4]
        q = self.solve(point, pitch, closing, current, signed=False)
        low, high = self.arm.limits[4] + np.array([ROLL_MARGIN_RAD, -ROLL_MARGIN_RAD])
        best = None
        for k in range(-3, 4):
            roll = q[4] + math.pi * k
            if not low <= roll <= high:
                continue
            option = np.r_[q[:4], roll]
            cost = abs(roll - current)
            if destination is not None:
                held = self.predicted_held(part, rotation, origin, option)
                target = destination(held, roll)
                if target is None:
                    continue
                cost += abs(target - roll)
            if best is None or cost < best[0]:
                best = (cost, roll)
        if best is None:
            raise PlanError(f'{self.side}: no grasp roll keeps the destination reachable')
        return best[1]

    def place_aligned(self, held, xy, local_dir, world_dir):
        """Top-down place at xy turning a block axis (local) onto a horizontal World dir."""
        score, closing, roll = self.roll_mapping(held, xy, VERTICAL, local_dir, world_dir,
                                                 self.current()[4])
        if score < ALIGN_MIN_COS:
            raise PlanError(f'{self.side}: cannot align block (best cos {score:.2f})')
        self.carry_height()
        self.place(held, xy, VERTICAL, closing, roll)

    def place_aligned_any(self, held, xy, choices):
        """Top-down place with whichever (local_dir, world_dir) needs the least joint5 turn."""
        near = self.current()[4]
        options = [self.roll_mapping(held, xy, VERTICAL, np.asarray(local_dir),
                                     np.asarray(world_dir), near)
                   for local_dir, world_dir in choices]
        top = max(score for score, _, _ in options)
        good = [(closing, roll) for score, closing, roll in options
                if score >= ALIGN_MIN_COS and score >= top - 1e-3]
        best = min(good, key=lambda item: abs(item[1] - near)) if good else None
        if best is None:
            raise PlanError(f'{self.side}: no alignment choice is reachable')
        self.carry_height()
        self.place(held, xy, VERTICAL, *best)

    def place_turned(self, held, xy, outward_local=None, pitches=(25, 30, 35, 40, 45, 50)):
        """Forward quarter turn: carry top-down, tip the gripper out and set the block down.

        Tipping the approach from straight down towards the arm's outward radial turns
        the block about the closing (tangential) axis: the face pointing outward ends up
        on top, the downward face ends up outward. `outward_local` selects which block
        axis must point outward before tipping (it must be normal to the closing axis).
        """
        radial = self.arm.radial(xy)
        tangent = np.array([-radial[1], radial[0], 0.0])
        out = np.r_[radial, 0.0]
        if outward_local is not None:
            score, closing, roll = self.roll_mapping(held, xy, VERTICAL, outward_local, out,
                                                     self.current()[4])
            if score < ALIGN_MIN_COS:
                raise PlanError(f'{self.side}: held block axis is not normal to the fingers')
        else:
            closing, roll = tangent, self.current()[4]
        top = np.r_[xy, self.mat_z + CARRY_HEIGHT_M]
        self.carry_height()
        q_top = self.solve(top, VERTICAL, closing, roll, clearance=False,
                           signed=outward_local is not None)
        # Tipping rotates about the closing axis, which must therefore be tangential.
        _, g_top = frame_matrix(self.arm, q_top)
        closing = g_top[:, 1]
        if abs(closing @ tangent) < 0.98:
            raise PlanError(f'{self.side}: closing axis is not tangential for the turn')
        self.go(q_top)
        last = None
        for degrees in pitches:
            pitch = math.radians(degrees)
            try:
                tip = self.solve(top - out * 0.03, pitch, closing, q_top[4], clearance=False)
                self.go(tip)
                self.place(held, xy, pitch, closing, tip[4], drop=0.004)
                return
            except PlanError as error:
                last = error
        raise last or PlanError('no tipping pitch')

    # ------------------------------------------------------------------ T docking
    def grasp_lean(self, part, rotation, origin, point, closing, pitches=(30, 25, 35, 20, 40, 45)):
        """Grasp from the robot side at a shallow pitch; returns (Held, pitch) or (None, None)."""
        last = None
        for degrees in pitches:
            for lift in (0.0, 0.002, 0.004):
                try:
                    p = point + np.array([0, 0, lift])
                    self.solve(p, math.radians(degrees), closing, signed=False)
                except PlanError as error:
                    last = error
                    continue
                return self.grasp(part, rotation, origin, p, math.radians(degrees),
                                  closing), math.radians(degrees)
        raise last or PlanError('no lean grasp')

    def held_pose_joints(self, held, point_local, target, direction_local, direction,
                         seed):
        """Sim joints putting a held block's local point on `target` and a local axis
        along `direction` (5 equations, 5 joints); None if outside the envelope."""
        from scipy.optimize import least_squares
        point_local = np.asarray(point_local, float)
        direction_local = np.asarray(direction_local, float)
        low, high = self.arm.limits.T

        def residual(q):
            tool, g = frame_matrix(self.arm, q)
            rotation, origin = self._pose_in_world(held, tool, g)
            return np.r_[rotation.apply(point_local) + origin - target,
                         0.05 * (rotation.apply(direction_local) - direction)]

        best = None
        for start in seed:
            fit = least_squares(residual, np.clip(start, low + 1e-6, high - 1e-6),
                                bounds=(low, high), xtol=1e-12, ftol=1e-14)
            error = np.abs(residual(fit.x))
            if error[:3].max() < 5e-4 and error[3:].max() < 0.05 * 0.03:
                if best is None or fit.cost < best[0]:
                    best = (fit.cost, fit.x)
        if best is None:
            self.log(f'{self.side}: held-pose residual {np.round(error, 4)} from {len(seed)} seeds')
        return None if best is None else best[1]

    def insert(self, held, hole_top, approach_m=0.015, depth_m=0.016, speed_s=2.0):
        """Hold the T leg-down over the hole centre and lower it in, then release."""
        current = self.current()
        seeds = [current]
        for degrees in (70, 80, 90, 100, 110):
            for near in (current[4], current[4] + math.pi, current[4] - math.pi):
                q = self.arm.inverse(hole_top + np.array([0, 0, 0.06]), math.radians(degrees),
                                     roll_near=near)
                if q is not None:
                    q[4] = near if self.arm.limits[4, 0] <= near <= self.arm.limits[4, 1] \
                        else current[4]
                    seeds.append(q)
        tip, down = [0, 0, 0.026], np.array([0.0, 0.0, -1.0])

        def joints_for(z_offset, seed):
            q = self.held_pose_joints(held, tip, hole_top + np.array([0, 0, z_offset]),
                                      [0, 0, 1], down, seed)
            if q is None:
                raise PlanError(f'{self.side}: cannot hold the leg vertical over the hole')
            return q

        above = joints_for(approach_m, seeds)
        lift = joints_for(approach_m + 0.04, [above] + seeds)
        self.carry_height()
        self.go(lift)
        q = above

        def descend(z_from, z_to, duration, precise):
            nonlocal q
            steps = max(4, int(math.ceil(abs(z_from - z_to) / STRAIGHT_WAYPOINT_M)))
            qs = []
            for k in range(1, steps + 1):
                q = joints_for(z_from + (z_to - z_from) * k / steps, [q, above])
                qs.append(q)
            self.go_path(qs, duration, precise=precise)

        docking_motion = getattr(self.rig, 'docking_motion', nullcontext)
        with docking_motion():
            self.go(above, precise=True)
            # Settle the lateral error just above the rim before entering the tight hole.
            entry = approach_m - ENTRY_ABOVE_M
            descend(approach_m, ENTRY_ABOVE_M, speed_s * entry / (approach_m + depth_m), True)
            entry_speed = getattr(self.rig, 'dock_entry_speed_m_s', ENTRY_SPEED_M_S)
            if (entry_speed > ENTRY_SPEED_M_S
                    and np.max(np.abs(self.current() - q)) > PRECISE_TOLERANCE_RAD):
                self.log(f'{self.side}: settling error at the rim; using the baseline insertion speed')
                entry_speed = ENTRY_SPEED_M_S
            descend(ENTRY_ABOVE_M, -depth_m, (ENTRY_ABOVE_M + depth_m) / entry_speed, True)
            self.rig.step_for(0.3)
            self.release(self.arm.pitch_of(q), retreat=0.0)
        return q

    # ------------------------------------------------------------------------ drag in
    def reach(self, point):
        """Horizontal distance from this arm's joint1 axis."""
        return float(np.linalg.norm(np.asarray(point[:2]) - self.arm.base_xy))

    def drag_in(self, part, rotation, origin, to_radius=DRAG_TO_RADIUS_M):
        """Put the closed fingers behind a far block and pull it towards the arm."""
        points = block_points(part, rotation, origin)
        centre = points.mean(axis=0)
        radial = self.arm.radial(centre)
        out = np.r_[radial, 0.0]
        far = max((points - centre)[:, :2] @ radial)
        tangent = np.array([-radial[1], radial[0], 0.0])
        self.rig.gripper(self.side, self.close_rad, 0.3)
        last = None
        options = [(d, h) for h in (0.010, 0.013, 0.016) for d in (60, 50, 70, 40)]
        for degrees, height in options:
            pitch = math.radians(degrees)
            behind = centre + out * (far + 0.014)
            behind[2] = self.mat_z + height
            end = np.r_[self.arm.base_xy + radial * (to_radius + far + 0.014), behind[2]]
            try:
                q = self.solve(behind, pitch, tangent, clearance=True, signed=False)
                self.solve(end, pitch, tangent, q[4], clearance=True)
                above = behind + np.array([0, 0, 0.05])
                self.go(self.solve(above, pitch, tangent, q[4], clearance=False))
                self.straight(above, behind, pitch, tangent, q[4], steps=3, duration=0.8)
                self.straight(behind, end, pitch, tangent, q[4], steps=6, duration=1.5)
                self.straight(end, end + np.array([0, 0, 0.05]), pitch, tangent, q[4], steps=2,
                              duration=0.5)
                return
            except PlanError as error:
                last = error
        raise last or PlanError('no drag pose')
