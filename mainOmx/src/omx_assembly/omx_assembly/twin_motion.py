"""Simulation-only timing for smooth, velocity-limited OMX twin moves."""

from dataclasses import dataclass
import math
from xml.etree import ElementTree

import numpy as np
from scipy.interpolate import BPoly, PPoly


@dataclass(frozen=True)
class MotionProfile:
    """Candidate settings for simulation trials."""

    max_acceleration_rad_s2: float
    dock_entry_speed_m_s: float
    gripper_open_rad: float
    precise_docking: bool = False


SIM_MOTION_PROFILES = {
    'moderate': MotionProfile(8.0, 0.014, 0.36),
    'fast': MotionProfile(12.0, 0.018, 0.40),
    'guarded': MotionProfile(12.0, 0.010, 0.40, precise_docking=True),
}


def motor_speed_limits(sim, fraction=0.8):
    """Use the lower of the twin's no-load speed and the model's URDF limit."""
    if sim.motors is None:
        raise ValueError('The datasheet motor model is required for the speed-limited profile')
    description = ElementTree.parse(sim.description / 'urdf/omx_f/omx_f.urdf')
    names = [f'joint{i}' for i in range(1, 6)] + ['gripper_joint_1']
    limits = {j.attrib['name']: float(j.find('limit').attrib['velocity'])
              for j in description.findall('joint') if j.findall('limit')}
    urdf = np.tile([limits[name] for name in names], 2)
    return fraction * np.minimum(sim.motors.no_load_speed_rad_s, urdf)


def _peak_derivative(polynomial, order):
    derivative = polynomial.derivative(order)
    roots = derivative.derivative().roots(discontinuity=False, extrapolate=False)
    points = np.r_[polynomial.x, roots[np.isfinite(roots)]]
    return np.max(np.abs(derivative(points)))


def smooth_setpoints(points, speed_limits, max_acceleration, duration, timestep):
    """Sample a C2 quintic joint path, stopped at the ends and monotone per segment."""
    points = np.asarray(points, float)
    increments = np.diff(points, axis=0)
    span = np.max(np.abs(increments), axis=1)
    points = points[np.r_[True, span > 0.0]]
    span = span[span > 0.0]
    if not len(span):
        return points
    knots = np.r_[0.0, np.cumsum(span)]
    slopes = np.diff(points, axis=0) / span[:, None]
    tangents = np.zeros_like(points)
    before, after = slopes[:-1], slopes[1:]
    tangent_limit = 1.25 * np.minimum(np.abs(before), np.abs(after))
    tangents[1:-1] = np.where(before * after > 0, np.sign(before) * tangent_limit, 0.0)
    path = BPoly.from_derivatives(knots, np.stack((points, tangents, np.zeros_like(points)), axis=1))
    # Find the actual extrema, since the outer control points alone can substantially
    # overestimate the peak and slow an otherwise feasible trajectory.
    extent = knots[-1]
    axes = [PPoly.from_bernstein_basis(BPoly(path.c[:, :, i], knots))
            for i in range(points.shape[1])]
    speed_time = extent * max(_peak_derivative(axis, 1) / limit
                              for axis, limit in zip(axes, speed_limits))
    accel_time = extent * math.sqrt(max(_peak_derivative(axis, 2) for axis in axes) / max_acceleration)
    steps = math.ceil(max(speed_time, accel_time, duration, timestep) / timestep)
    return path(np.linspace(0.0, extent, steps + 1)[1:])
