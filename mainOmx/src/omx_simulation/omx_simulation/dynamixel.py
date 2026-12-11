"""Simulate the documented OMX-F actuator limits and position profile."""

import mujoco
import numpy as np

from .joints import SIDES


class OmxFollowerMotors:
    """Apply ROBOTIS data-sheet limits to the two simulated followers."""

    # XL430 nominal 12 V, XL330 nominal 5 V. Stall values are peak limits.
    # The XL330 data sheet gives 0.354 N m/A at 5 V. The ROS 2 OMX-F
    # configuration and recorded Task 5 URDF both specify 600 mA for the gripper.
    _STALL_NM = np.tile([1.50] * 3 + [0.52, 0.52, 0.600 * 0.354], len(SIDES))
    _VOLTAGE_STALL_NM = np.tile([1.50] * 3 + [0.52] * 3, len(SIDES))
    _NO_LOAD_RAD_S = np.tile(np.deg2rad([61 * 6] * 3 + [103 * 6] * 3), len(SIDES))
    # Drive Mode 4 means time-based motion. Registers 112 and 108 are in ms.
    _MOVE_S = 0.050
    _RAMP_S = 0.025

    SERVO_KEYS = {'kp_nm_per_rad', 'kd_nm_s_per_rad', 'frictionloss_nm', 'derivative_on_error',
                  'source', 'status'}

    @property
    def no_load_speed_rad_s(self):
        return self._NO_LOAD_RAD_S.copy()

    def __init__(self, model, actuators, servo=None):
        self.model = model
        self.actuators = actuators
        self.lead = None
        self.control_range = model.actuator_ctrlrange[actuators].T
        if (not np.all(model.actuator_trntype[actuators] == mujoco.mjtTrn.mjTRN_JOINT)
                or not np.all(model.actuator_gear[actuators, 0] == 1.0)):
            raise ValueError('OMX-F motor model requires unit-gear joint actuators')
        self.dofs = model.jnt_dofadr[model.actuator_trnid[actuators, 0]]
        self.model.actuator_forcerange[actuators] = np.column_stack(
            (-self._STALL_NM, self._STALL_NM))
        self.model.actuator_forcelimited[actuators] = True
        if servo is not None:
            self._apply_servo(servo)
        self.reset(np.zeros(len(actuators)), 0.)

    def _apply_servo(self, servo):
        """Replace the MJCF servo gains with per-joint values (joint1-5, gripper, per side)."""
        if not isinstance(servo, dict) or not set(servo) <= self.SERVO_KEYS:
            raise ValueError('Motor servo settings contain an unknown key')
        joints = len(self.actuators) // len(SIDES)

        def per_joint(key, allow_none=False):
            values = servo.get(key)
            if values is None:
                return None
            if not isinstance(values, list) or len(values) != joints:
                raise ValueError(f'Motor servo {key} needs one value per joint')
            given = [v for v in values if not (allow_none and v is None)]
            if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in given):
                raise ValueError(f'Motor servo {key} must be numeric')
            if not np.isfinite(given).all() or np.any(np.array(given, float) < 0):
                raise ValueError(f'Motor servo {key} must be finite and non-negative')
            out = np.array([np.nan if v is None else v for v in values], dtype=float)
            return np.tile(out, len(SIDES))

        kp = per_joint('kp_nm_per_rad')
        kd = per_joint('kd_nm_s_per_rad')
        friction = per_joint('frictionloss_nm', allow_none=True)
        if kp is None or kd is None or np.any(kp <= 0):
            raise ValueError('Motor servo settings need positive kp and non-negative kd')
        self.model.actuator_gainprm[self.actuators, 0] = kp
        self.model.actuator_biasprm[self.actuators, 1] = -kp
        self.model.actuator_biasprm[self.actuators, 2] = -kd
        if friction is not None:
            keep = np.isfinite(friction)
            self.model.dof_frictionloss[self.dofs[keep]] = friction[keep]
        derivative = servo.get('derivative_on_error', False)
        if not isinstance(derivative, bool):
            raise ValueError('Motor servo derivative_on_error must be a boolean')
        if derivative:
            # D on the tracking error: kp (r - q) + kd (r' - q') = kp (r + kd/kp r' - q) - kd q'
            self.lead = kd / kp

    def reset(self, target, time):
        """Start at the initialized pose, with a stationary reference."""
        self.target = target.copy()
        self.start = target.copy()
        self.started_at = np.full_like(target, time)
        self.start_velocity = np.zeros_like(target)

    def _reference(self, time):
        elapsed = np.clip(time - self.started_at, 0., self._MOVE_S)
        ramp_up = np.minimum(elapsed, self._RAMP_S)
        ramp_down = np.maximum(elapsed - self._RAMP_S, 0.)
        peak = (self.target - self.start) / self._RAMP_S - 0.5 * self.start_velocity
        accel = (peak - self.start_velocity) / self._RAMP_S
        decel = -peak / self._RAMP_S
        position = (self.start + self.start_velocity * ramp_up + 0.5 * accel * ramp_up**2
                    + peak * ramp_down + 0.5 * decel * ramp_down**2)
        velocity = self.start_velocity + accel * ramp_up + decel * ramp_down
        return position, velocity

    def prepare_step(self, data):
        """Update the servo reference and signed torque envelope for one physics tick."""
        position, velocity = self._reference(data.time + self.model.opt.timestep)
        if self.lead is not None:
            position = position + self.lead * velocity
        data.ctrl[self.actuators] = np.clip(position, *self.control_range)
        # The straight line between stall and no load is an approximation.
        # The current cap applies separately from the gripper's voltage limit.
        speed = data.qvel[self.dofs] / self._NO_LOAD_RAD_S
        available = np.clip(1 - speed[:, None] * [-1, 1], 0., 1.)
        available *= self._VOLTAGE_STALL_NM[:, None]
        limits = np.minimum(available, self._STALL_NM[:, None])
        self.model.actuator_forcerange[self.actuators] = limits * [-1, 1]

    def set_target(self, target, time):
        """Replan changed channels from their current reference position and speed."""
        changed = target != self.target
        if changed.any():
            position, speed = self._reference(time)
            self.start[changed] = position[changed]
            self.start_velocity[changed] = speed[changed]
            self.target[changed] = target[changed]
            self.started_at[changed] = time
