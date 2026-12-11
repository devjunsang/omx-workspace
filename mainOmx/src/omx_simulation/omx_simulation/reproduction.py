"""Quantify replay reproduction error without changing the scene or the recordings."""
# All three replay modes run on the same episode. Each sampled row stores the simulated
# joints, the recorded follower state and leader action, the URDF end_effector_link
# position, the finger-pad midpoint and the pose of the movable parts. Nothing here
# tunes joint offsets or base placement.
import csv
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from .joints import CHANNELS, SIDES
from .replay import calibrated_episode, Replay

PARTS = ('male', 'female')
# Geom group 3 holds the collision meshes of the ROBOTIS MJCF.
COLLISION_GROUP = 3


def _mesh_world_vertices(model, data, geom):
    mesh = model.geom_dataid[geom]
    start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
    return data.geom_xpos[geom] + model.mesh_vert[start:start + count] @ data.geom_xmat[
        geom].reshape(3, 3).T


class Probe:
    """Read named geometric quantities of the compiled twin."""

    def __init__(self, sim):
        self.sim = sim
        m = sim.model
        self.fingers = {}
        for side in SIDES:
            ids = [m.body(f'{side}/link{i}').id for i in (6, 7)]
            self.fingers[side] = {
                body: [g for g in range(m.ngeom) if m.geom_bodyid[g] == body
                       and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH
                       and m.geom_group[g] == COLLISION_GROUP] for body in ids}
        self.part_visual = {p: m.geom(f'{p}_visual').id for p in PARTS}
        self.part_collision = {p: [g for g in range(m.ngeom)
                                   if m.geom_bodyid[g] == m.body(p).id
                                   and m.geom_contype[g]] for p in PARTS}
        self.finger_ids = {side: {g for gs in self.fingers[side].values() for g in gs
                                  if m.geom_contype[g] or m.geom_conaffinity[g]}
                           for side in SIDES}

    def finger_pads(self, side):
        """Return each finger's distal 15 mm centroid in World and the lowest finger point."""
        m, d = self.sim.model, self.sim.data
        link5 = d.body(f'{side}/link5')
        rotation = link5.xmat.reshape(3, 3)
        pads, lowest = [], math.inf
        for geoms in self.fingers[side].values():
            # The first mesh is the complete CAD shape, retained for pad measurement.
            points = _mesh_world_vertices(m, d, geoms[0])
            lowest = min(lowest, float(points[:, 2].min()))
            local_x = (points - link5.xpos) @ rotation[:, 0]
            pads.append(points[local_x > local_x.max() - 0.015].mean(axis=0))
        return pads, lowest

    def part_box(self, part):
        """Return the World AABB of a part's visual mesh."""
        points = _mesh_world_vertices(self.sim.model, self.sim.data, self.part_visual[part])
        return points.min(axis=0), points.max(axis=0)

    def finger_part_distance(self, side, part):
        """Signed minimum distance between finger collision meshes and part collision boxes."""
        m, d = self.sim.model, self.sim.data
        best = math.inf
        for finger in self.finger_ids[side]:
            for geom in self.part_collision[part]:
                best = min(best, mujoco.mj_geomDistance(m, d, finger, geom, 0.2, None))
        return best

    def finger_part_contacts(self, side, part):
        d = self.sim.data
        parts = set(self.part_collision[part])
        fingers = self.finger_ids[side]
        return sum(1 for c in d.contact[:d.ncon]
                   if (c.geom1 in fingers and c.geom2 in parts)
                   or (c.geom2 in fingers and c.geom1 in parts))


def _header(side):
    names = [f'sim.{c}' for c in CHANNELS] + [f'state.{c}' for c in CHANNELS]
    names += [f'action.{c}' for c in CHANNELS]
    for s in SIDES:
        names += [f'{s}.tcp_{a}_m' for a in 'xyz']
    names += [f'{side}.pad_mid_{a}_m' for a in 'xyz'] + [f'{side}.finger_min_z_m']
    for part in PARTS:
        names += [f'{part}.center_{a}_m' for a in 'xyz'] + [f'{part}.top_z_m']
    names += [f'{side}.finger_male_distance_m', f'{side}.finger_male_contacts']
    return ['time_s'] + names


def shifted_episode(episode, offsets):
    """Return a simulation-side copy with constant joint offsets added to both tracks."""
    return calibrated_episode(episode, {'joint_offsets_rad': offsets})


def run_mode(sim, episode, mode, side, rate_hz, sim_episode=None):
    """Sample one replay mode on a fixed grid in the episode clock."""
    replay = Replay(sim, sim_episode or episode, mode)
    probe = Probe(sim)
    times = np.arange(episode.begin, episode.end, 1 / rate_hz)
    rows = []
    for t in times:
        replay.sample(t)
        d = sim.data
        row = [t - episode.begin, *sim.state(), *episode.state.at(t),
               *episode.action.at(t, hold=True)]
        for s in SIDES:
            row += list(d.body(f'{s}/end_effector_link').xpos)
        pads, lowest = probe.finger_pads(side)
        row += list((pads[0] + pads[1]) / 2) + [lowest]
        for part in PARTS:
            low, high = probe.part_box(part)
            row += list((low + high) / 2) + [high[2]]
        row += [probe.finger_part_distance(side, 'male'),
                probe.finger_part_contacts(side, 'male')]
        rows.append(row)
    metrics = {'physics_steps': replay.steps, 'actuator_clipped_steps': replay.limited_steps,
               'max_normal_contact_n': replay.max_normal_force if mode == 'action' else None,
               'max_penetration_m': replay.max_penetration if mode == 'action' else None}
    return np.asarray(rows, float), metrics


def write_csv(path, header, rows):
    with Path(path).open('x', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(header)
        writer.writerows([[f'{v:.9g}' for v in row] for row in rows])


def grasp_events(episode, side):
    """Detect closing intervals of the measured gripper from the follower state."""
    index = CHANNELS.index(f'{side}.gripper_joint_1')
    t, g = episode.state.time, episode.state.values[:, index]
    open_level, closed_level = np.percentile(g, 95), np.percentile(g, 5)
    if open_level - closed_level < 0.1:
        return []
    half = (open_level + closed_level) / 2
    events, closed = [], g < half
    for i in np.flatnonzero(np.diff(closed.astype(int)) == 1):
        # Start: last open sample before the crossing, end: first settled closed sample.
        start = i
        while start > 0 and g[start - 1] >= g[start] - 1e-4 and g[start] < open_level - 0.02:
            start -= 1
        reopen = np.flatnonzero(~closed[i + 1:])
        run_end = i + 1 + (reopen[0] if len(reopen) else len(g) - i - 1)
        # Settled: first sample within 5 mrad of the minimum of this closed run.
        floor = g[i + 1:run_end].min()
        end = i + 1 + int(np.argmax(g[i + 1:run_end] <= floor + 0.005))
        events.append({'close_start_s': float(t[start] - episode.begin),
                       'half_closed_s': float(t[i + 1] - episode.begin),
                       'settled_s': float(t[end] - episode.begin),
                       'open_rad': float(open_level), 'settled_rad': float(g[end])})
    return events


def joint_audit(sim, episode):
    """Compare recorded ranges with MJCF ranges and actuator control limits."""
    m = sim.model
    result = {}
    for i, channel in enumerate(CHANNELS):
        joint = m.joint(channel.replace('.', '/'))
        low, high = m.actuator_ctrlrange[sim.actuators[i]]
        values = {'state': episode.state.values[:, i], 'action': episode.action.values[:, i]}
        result[channel] = {
            'mjcf_range_rad': joint.range.tolist(), 'ctrl_range_rad': [float(low), float(high)],
            **{f'{k}_min_max_rad': [float(v.min()), float(v.max())] for k, v in values.items()},
            **{f'{k}_samples_outside_range': int(np.sum((v < joint.range[0] - 1e-9)
                                                        | (v > joint.range[1] + 1e-9)))
               for k, v in values.items()},
            'action_minus_state_mean_rad': float(np.mean(
                episode.action.at(episode.state.time, hold=True)[:, i] - values['state'])),
        }
    return result


def scene_heights(sim):
    """Report every height that sets the vertical relation between gripper and parts."""
    m, d = sim.model, sim.data
    table, mat = m.geom('table'), m.geom('mat')
    probe = Probe(sim)
    report = {'table_top_z_m': float(table.pos[2] + table.size[2]),
              'mat_top_z_m': float(mat.pos[2] + mat.size[2]),
              'mat_thickness_m': float(2 * mat.size[2])}
    for side in SIDES:
        report[f'{side}_link0_xyz_m'] = d.body(f'{side}/link0').xpos.tolist()
        report[f'{side}_joint2_axis_z_m'] = float(d.body(f'{side}/link2').xpos[2])
    for part in PARTS:
        low, high = probe.part_box(part)
        report[f'{part}_aabb_min_m'] = low.tolist()
        report[f'{part}_aabb_max_m'] = high.tolist()
    return report


def _grasp_error(rows, header, at_s, side):
    col = {name: i for i, name in enumerate(header)}
    i = int(np.argmin(np.abs(rows[:, 0] - at_s)))
    get = lambda *names: np.array([rows[i, col[n]] for n in names])  # noqa: E731
    tcp = get(*(f'{side}.tcp_{a}_m' for a in 'xyz'))
    pad = get(*(f'{side}.pad_mid_{a}_m' for a in 'xyz'))
    part = get(*(f'male.center_{a}_m' for a in 'xyz'))
    return {'time_s': float(rows[i, 0]),
            'tcp_xyz_m': tcp.tolist(), 'pad_mid_xyz_m': pad.tolist(),
            'male_center_xyz_m': part.tolist(),
            'male_top_z_m': float(rows[i, col['male.top_z_m']]),
            'tcp_minus_male_center_m': (tcp - part).tolist(),
            'pad_mid_minus_male_center_m': (pad - part).tolist(),
            'finger_min_z_minus_male_top_m': float(rows[i, col[f'{side}.finger_min_z_m']]
                                                   - rows[i, col['male.top_z_m']]),
            'finger_male_distance_m': float(rows[i, col[f'{side}.finger_male_distance_m']]),
            'finger_male_contacts': int(rows[i, col[f'{side}.finger_male_contacts']])}


def plot(results, header, events, side, output):
    """Draw joint and TCP comparisons; color follows the replay mode."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    colors = {'state': '#257de0', 'action_qpos': '#f47230', 'action': '#00b894'}
    styles = {'state': '-', 'action_qpos': '--', 'action': ':'}
    col = {name: i for i, name in enumerate(header)}

    def mark(ax):
        for e in events:
            ax.axvspan(e['close_start_s'], e['settled_s'], color='#999999', alpha=0.15, lw=0)
        ax.grid(color='#e5e5e5', lw=0.6)
        for spine in ('top', 'right'):
            ax.spines[spine].set_visible(False)

    fig, axes = plt.subplots(6, 1, figsize=(10, 13), sharex=True)
    for ax, joint in zip(axes, ('joint1', 'joint2', 'joint3', 'joint4', 'joint5',
                                'gripper_joint_1')):
        name = f'{side}.{joint}'
        for mode, rows in results.items():
            ax.plot(rows[:, 0], rows[:, col[f'sim.{name}']], styles[mode], color=colors[mode],
                    lw=2, label=f'sim ({mode})')
        ax.plot(rows[:, 0], rows[:, col[f'state.{name}']], color='#333333', lw=1,
                label='recorded observation.state')
        ax.set_ylabel(f'{joint}\n[rad]')
        mark(ax)
    axes[0].legend(loc='upper left', ncol=4, fontsize=8, frameon=False)
    axes[-1].set_xlabel('episode time [s] (grey: gripper closing)')
    fig.suptitle(f'{side} arm joints by replay mode', x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(output / 'joints.png', dpi=110)
    plt.close(fig)

    fig, axes = plt.subplots(4, 1, figsize=(10, 11), sharex=True)
    for ax, axis in zip(axes[:3], 'xyz'):
        for mode, rows in results.items():
            ax.plot(rows[:, 0], rows[:, col[f'{side}.tcp_{axis}_m']] * 1000, styles[mode],
                    color=colors[mode], lw=2, label=mode)
        ax.set_ylabel(f'TCP {axis} [mm]')
        mark(ax)
    axes[0].legend(loc='upper left', ncol=3, fontsize=8, frameon=False)
    ax = axes[3]
    for mode, rows in results.items():
        ax.plot(rows[:, 0], rows[:, col[f'{side}.finger_min_z_m']] * 1000, styles[mode],
                color=colors[mode], lw=2, label=f'finger lowest z ({mode})')
    rows = results['state']
    ax.plot(rows[:, 0], rows[:, col['male.top_z_m']] * 1000, color='#333333', lw=1,
            label='T part top z (initial)')
    ax.plot(rows[:, 0], rows[:, col['male.center_z_m']] * 1000, color='#333333', lw=1, ls='-.',
            label='T part center z (initial)')
    ax.set_ylabel('World z [mm]')
    ax.set_xlabel('episode time [s] (grey: gripper closing)')
    ax.legend(loc='upper left', ncol=2, fontsize=8, frameon=False)
    mark(ax)
    fig.suptitle(f'{side} TCP (URDF end_effector_link) in World by replay mode',
                 x=0.01, ha='left')
    fig.tight_layout()
    fig.savefig(output / 'tcp_xyz.png', dpi=110)
    plt.close(fig)


def video_sheet(sim, episode, camera_times, videos, times, output, mapping):
    """Place real frames (aligned by recv_ns) beside state-mode renders."""
    import cv2
    from .replay import render_camera

    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    rows = []
    with mujoco.Renderer(sim.model, 240, 320) as renderer:
        for t in times:
            sim.set_state(episode.state.at(episode.begin + t))
            tiles = []
            for real, simulated in mapping.items():
                recv = camera_times[real]
                index = int(np.argmin(np.abs(recv - (episode.begin + t))))
                cap = cv2.VideoCapture(str(videos / f'{real}.mp4'))
                cap.set(cv2.CAP_PROP_POS_FRAMES, index)
                ok, frame = cap.read()
                cap.release()
                if not ok:
                    raise ValueError(f'Cannot decode {real} frame {index}')
                frame = cv2.resize(frame, (320, 240))
                image = cv2.cvtColor(render_camera(renderer, sim, simulated, option),
                                     cv2.COLOR_RGB2BGR)
                for tile, label in ((frame, f'{real} real t={t:.2f}s'),
                                    (image, f'{simulated} sim (state)')):
                    cv2.putText(tile, label, (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                                (0, 255, 255), 1)
                tiles += [frame, image]
            rows.append(np.hstack(tiles))
    cv2.imwrite(str(output), np.vstack(rows))


def camera_lag(episode, camera_times, videos, side):
    """Cross-correlate image motion with joint speed to check recv_ns alignment."""
    import cv2

    index = [CHANNELS.index(f'{side}.joint{i}') for i in range(1, 6)]
    t = episode.state.time
    q = episode.state.values[:, index]
    speed = np.r_[0, np.linalg.norm(np.diff(q, axis=0), axis=1) / np.diff(t)]
    grid = np.arange(episode.begin + 0.5, episode.end - 0.5, 0.01)
    joint_speed = np.interp(grid, t, speed)
    result = {}
    for camera, recv in camera_times.items():
        cap = cv2.VideoCapture(str(videos / f'{camera}.mp4'))
        previous, motion = None, []
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            gray = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (160, 120)).astype(float)
            motion.append(0.0 if previous is None else float(np.mean(np.abs(gray - previous))))
            previous = gray
        cap.release()
        n = min(len(motion), len(recv))
        scores = [(float(np.corrcoef(joint_speed, np.interp(grid, recv[:n] - lag,
                                                            motion[:n]))[0, 1]), float(lag))
                  for lag in np.arange(-1.5, 1.5001, 0.01)]
        r, lag = max(scores)
        result[camera] = {'video_lag_vs_joints_s': round(lag, 3), 'correlation': r,
                          'decoded_frames': len(motion), 'timestamps': len(recv)}
    return result


def reproduce(sim, episode, output, *, side='right', rate_hz=50, camera_times=None,
              camera_headers=None, videos=None, mapping=None, source=None,
              joint_offsets=None):
    """Run all three modes and store CSV, plots and a JSON summary under ``output``."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    header = _header(side)
    results, metrics = {}, {}
    # The reported recorded columns stay in the source convention.
    calibration = sim.config.get('replay_calibration', {})
    offsets = {**calibration.get('joint_offsets_rad', {}), **(joint_offsets or {})}
    sim_episode = calibrated_episode(
        episode, {**calibration, 'joint_offsets_rad': offsets}) if calibration or offsets else None
    for mode in Replay.MODES:
        rows, metrics[mode] = run_mode(sim, episode, mode, side, rate_hz, sim_episode)
        write_csv(output / f'replay_{mode}.csv', header, rows)
        results[mode] = rows
    events = grasp_events(episode, side)
    plot(results, header, events, side, output)
    initial = sim_episode or episode
    sim.reset(initial.state.at(initial.begin))
    summary = {
        'source': source, 'clock_type': episode.clock, 'side': side, 'rate_hz': rate_hz,
        'simulation_joint_offsets_rad': offsets,
        'tcp_definition': 'URDF/MJCF end_effector_link (link5 + [0.09193, -0.0016, 0] m)',
        'pad_definition': 'centroid of the distal 15 mm of each finger collision mesh, '
                          'midpoint of both fingers (simulation-only diagnostic)',
        'modes': {'state': 'follower joint_states -> qpos, mj_forward',
                  'action_qpos': 'leader joint_trajectory (zero-order hold) -> qpos, mj_forward',
                  'action': 'leader joint_trajectory -> position actuators, mj_step'},
        'replay_metrics': metrics,
        'grasp_events': events,
        'scene_heights_initial': scene_heights(sim),
        'joint_audit': joint_audit(sim, episode),
    }
    if 'gripper_affine' in calibration:
        summary['simulation_gripper_affine'] = calibration['gripper_affine']
    col = {name: i for i, name in enumerate(header)}
    summary['grasp_error'] = {
        mode: [{k: _grasp_error(rows, header, e[k], side) for k in ('half_closed_s', 'settled_s')}
               for e in events] for mode, rows in results.items()}
    ref = results['state']
    tcp = [col[f'{side}.tcp_{a}_m'] for a in 'xyz']
    summary['tcp_difference_vs_state_mode_m'] = {
        mode: {'rmse_xyz': np.sqrt(np.mean((rows[:, tcp] - ref[:, tcp])**2, axis=0)).tolist(),
               'max_abs_xyz': np.max(np.abs(rows[:, tcp] - ref[:, tcp]), axis=0).tolist()}
        for mode, rows in results.items() if mode != 'state'}
    lift = results['action'][:, col['male.center_z_m']]
    summary['action_mode_male_center_z_change_m'] = [float(lift.min() - lift[0]),
                                                     float(lift.max() - lift[0])]
    if camera_times:
        summary['camera_alignment'] = camera_lag(episode, camera_times, videos, side)
        if camera_headers:
            for camera, recv in camera_times.items():
                summary['camera_alignment'][camera]['recv_minus_header_ms_median'] = float(
                    np.median(recv - camera_headers[camera]) * 1000)
        times = sorted({round(e[k], 2) for e in events
                        for k in ('close_start_s', 'half_closed_s', 'settled_s')})
        if times:
            video_sheet(sim, sim_episode or episode, camera_times, videos, times,
                        output / 'grasp_real_vs_sim.jpg', mapping)
    with (output / 'summary.json').open('x') as file:
        json.dump(summary, file, ensure_ascii=False, indent=2, allow_nan=False)
        file.write('\n')
    return summary
