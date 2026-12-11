"""Plan teleoperated plane touches and estimate per-arm joint zero offsets from them."""
# The operator moves the Leader arm so that the closed Follower gripper lightly touches a
# flat rigid surface and holds still for at least one second at each pose. The recorded
# Follower joint_states are then compared with the MJCF: for the correct offsets the
# lowest point of link5-link7 must lie on the surface plane at every touch.
# Nothing here publishes commands. Planned poses are guidance for manual teleoperation.
import csv
import json
import math
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares

from .joints import CHANNELS

TOUCH_BODIES = ('link5', 'link6', 'link7')
# Joints 2-4 are the pitch chain that sets TCP height. Joint1 does not change height.
DEFAULT_OFFSET_JOINTS = ('joint2', 'joint3', 'joint4')
COLLISION_GROUP = 3


class LowestPoint:
    """Find the lowest collision-mesh point of one arm's distal links."""

    def __init__(self, sim, side):
        self.sim, self.side = sim, side
        m = sim.model
        bodies = {m.body(f'{side}/{name}').id: name for name in TOUCH_BODIES}
        self.geoms = [(g, bodies[m.geom_bodyid[g]]) for g in range(m.ngeom)
                      if m.geom_bodyid[g] in bodies and m.geom_group[g] == COLLISION_GROUP
                      and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
        self.vertices = []
        for geom, _ in self.geoms:
            mesh = m.geom_dataid[geom]
            start, count = m.mesh_vertadr[mesh], m.mesh_vertnum[mesh]
            self.vertices.append(m.mesh_vert[start:start + count].copy())

    def __call__(self, q):
        """Return (World point, body name) of the lowest point for twelve joint values."""
        self.sim.set_state(q)
        d = self.sim.data
        best, body = None, None
        for (geom, name), local in zip(self.geoms, self.vertices):
            points = d.geom_xpos[geom] + local @ d.geom_xmat[geom].reshape(3, 3).T
            index = int(np.argmin(points[:, 2]))
            if best is None or points[index, 2] < best[2]:
                best, body = points[index], name
        return best.copy(), body


def _indices(side, joints):
    return [CHANNELS.index(f'{side}.{joint}') for joint in joints]


def plan(sim, side, *, reaches=(0.13, 0.18, 0.23), inward_azimuths_deg=(-15, 5, 25),
         pitches_deg=(90, 45, 20), surface_z=None, gripper_rad=0.0):
    """Solve nominal-model poses whose lowest point touches the surface at spread targets."""
    # Positive azimuths turn toward the table center for either arm, so both plans stay on
    # the mat. Pitch is the downward tool angle of link5 (90 deg points straight down).
    m = sim.model
    surface_z = (m.geom('mat').pos[2] + m.geom('mat').size[2]) if surface_z is None \
        else surface_z
    lowest = LowestPoint(sim, side)
    base = sim.data.body(f'{side}/link0')
    sim.reset()
    origin = base.xpos.copy()
    rotation = base.xmat.reshape(3, 3).copy()
    arm = _indices(side, ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1'))
    rest = sim.state()
    poses = []
    for pitch in pitches_deg:
        for reach in reaches:
            for azimuth in inward_azimuths_deg:
                # Base +Y turns toward World -X: inward for the right arm, outward for the left.
                a = math.radians(azimuth if side == 'right' else -azimuth)
                target = origin + rotation @ np.array([reach * math.cos(a),
                                                       reach * math.sin(a), 0.0])
                target[2] = surface_z
                q = rest.copy()
                q[arm[4]], q[arm[5]] = 0.0, gripper_rad

                def residual(x):
                    q[arm[:4]] = x
                    point, _ = lowest(q)
                    return np.r_[point - target, 0.05 * (x[1] + x[2] + x[3]
                                                         - math.radians(pitch))]

                x0 = np.array([a, 0.0, 0.6, math.radians(pitch) - 0.6])
                result = least_squares(residual, x0, x_scale=0.5)
                q[arm[:4]] = result.x
                point, body = lowest(q)
                error = float(np.linalg.norm(point - target))
                poses.append({
                    'id': len(poses) + 1, 'side': side, 'reach_m': reach,
                    'azimuth_deg': azimuth, 'tool_pitch_down_deg': pitch,
                    'target_world_xyz_m': target.tolist(), 'touch_body': body,
                    'ik_error_m': error, 'usable': bool(error < 1e-3),
                    'joints_rad': {j: float(q[i]) for j, i in zip(
                        ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1'),
                        arm)}})
    return {'surface_z_m': float(surface_z), 'model': 'nominal MJCF (offsets unknown)',
            'note': 'MOCK_ONLY guidance for manual Leader teleoperation; not a command file',
            'poses': poses}


def write_plan(sim, result, output):
    """Store the pose table and one preview image per pose."""
    import cv2

    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    with (output / 'touch_plan.json').open('x') as file:
        json.dump(result, file, ensure_ascii=False, indent=2)
        file.write('\n')
    names = ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1')
    with (output / 'touch_plan.csv').open('x', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['id', 'usable', 'reach_m', 'azimuth_deg', 'tool_pitch_down_deg',
                         'target_x_m', 'target_y_m', 'touch_body',
                         *[f'{n}_rad' for n in names], *[f'{n}_deg' for n in names]])
        for pose in result['poses']:
            values = [pose['joints_rad'][n] for n in names]
            writer.writerow([pose['id'], pose['usable'], pose['reach_m'], pose['azimuth_deg'],
                             pose['tool_pitch_down_deg'],
                             *[f'{v:.4f}' for v in pose['target_world_xyz_m'][:2]],
                             pose['touch_body'], *[f'{v:.4f}' for v in values],
                             *[f'{math.degrees(v):.1f}' for v in values]])
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    tiles = []
    with mujoco.Renderer(sim.model, 240, 320) as renderer:
        for pose in result['poses']:
            q = sim.state()
            for joint, value in pose['joints_rad'].items():
                q[CHANNELS.index(f"{pose['side']}.{joint}")] = value
            sim.set_state(q)
            renderer.update_scene(sim.data, camera='overview', scene_option=option)
            image = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
            label = (f"#{pose['id']} r={pose['reach_m']:.2f} az={pose['azimuth_deg']} "
                     f"pitch={pose['tool_pitch_down_deg']}")
            cv2.putText(image, label, (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
            tiles.append(image)
    while len(tiles) % 3:
        tiles.append(np.full_like(tiles[0], 255))
    rows = [np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)]
    cv2.imwrite(str(output / 'touch_plan_preview.jpg'), np.vstack(rows))


def detect_touches(sim, episode, side, *, max_speed=0.03, min_hold_s=1.0, max_height_m=0.06,
                   span_s=0.5, merge_rad=0.03):
    """Return median Follower poses of still holds whose nominal lowest point is near the mat."""
    # Speed over a 0.5 s span ignores single encoder ticks and hand tremor; consecutive
    # holds at the same pose (a brief re-adjustment) are merged into one touch.
    arm = _indices(side, ('joint1', 'joint2', 'joint3', 'joint4', 'joint5'))
    grid = np.arange(episode.state.time[0], episode.state.time[-1], 0.02)
    values = np.column_stack([np.interp(grid, episode.state.time, episode.state.values[:, i])
                              for i in range(episode.state.values.shape[1])])
    half = max(1, int(round(span_s / 2 / 0.02)))
    padded = np.pad(values[:, arm], ((half, half), (0, 0)), mode='edge')
    speed = np.linalg.norm(padded[2 * half:] - padded[:-2 * half], axis=1) / (2 * half * 0.02)
    still = speed < max_speed
    lowest = LowestPoint(sim, side)
    segments = []
    edges = np.flatnonzero(np.diff(np.r_[0, still.astype(int), 0]))
    for start, end in zip(edges[::2], edges[1::2]):
        q = np.median(values[start:end], axis=0)
        if segments and np.abs(q[arm] - segments[-1][2][arm]).max() < merge_rad:
            first = segments[-1][0]
            segments[-1] = (first, end, np.median(values[first:end], axis=0))
        else:
            segments.append((start, end, q))
    touches = []
    for start, end, q in segments:
        # Holds touching the episode start or end are the rest pose, not a touch.
        if grid[end - 1] - grid[start] < min_hold_s or start == 0 or end == len(grid):
            continue
        point, body = lowest(q)
        if point[2] > max_height_m:
            continue
        touches.append({'start_s': float(grid[start] - episode.begin),
                        'end_s': float(grid[end - 1] - episode.begin),
                        'q': q, 'nominal_lowest_xyz_m': point.tolist(), 'touch_body': body})
    return touches


def solve(sim, touches, side, *, joints=DEFAULT_OFFSET_JOINTS, surface_z=None,
          free_surface=False):
    """Least-squares joint offsets so that every touch lies on the surface plane."""
    m = sim.model
    surface = (m.geom('mat').pos[2] + m.geom('mat').size[2]) if surface_z is None \
        else surface_z
    indices = _indices(side, joints)
    lowest = LowestPoint(sim, side)
    if len(touches) < len(joints) + int(free_surface) + 2:
        raise ValueError('Too few touches for the requested unknowns')

    def residual(x):
        offsets, plane = x[:len(joints)], (x[-1] if free_surface else surface)
        out = []
        for touch in touches:
            q = touch['q'].copy()
            q[indices] += offsets
            out.append(lowest(q)[0][2] - plane)
        return np.asarray(out)

    x0 = np.r_[np.zeros(len(joints)), [surface] if free_surface else []]
    before = residual(x0)
    result = least_squares(residual, x0, diff_step=1e-4)
    after = result.fun
    dof = max(1, len(after) - len(x0))
    sigma = math.sqrt(float(after @ after) / dof)
    jtj = result.jac.T @ result.jac
    covariance = sigma**2 * np.linalg.pinv(jtj)
    names = [f'{side}.{j}' for j in joints] + (['surface_z_m'] if free_surface else [])
    return {
        'side': side, 'touches': len(touches), 'unknowns': names,
        'estimate': dict(zip(names, result.x.tolist())),
        'std_error': dict(zip(names, np.sqrt(np.diag(covariance)).tolist())),
        'jacobian_condition': float(np.linalg.cond(result.jac)),
        'surface_z_m': float(result.x[-1] if free_surface else surface),
        'residual_rms_before_m': float(np.sqrt(np.mean(before**2))),
        'residual_rms_after_m': float(np.sqrt(np.mean(after**2))),
        'residual_max_after_m': float(np.max(np.abs(after))),
        'per_touch': [{'episode': touch.get('episode'),
                       'start_s': touch.get('start_s'), 'end_s': touch.get('end_s'),
                       'touch_body': touch.get('touch_body'),
                       'height_before_m': float(b), 'height_after_m': float(a)}
                      for touch, b, a in zip(touches, before, after)],
        'status': 'UNVERIFIED until checked with independent touches and replay',
    }
