"""Estimate where each part lay at the start of a recorded episode from the first grasp of each arm.

    python3 mainOmx/isaac_sim/reconstruct_part_poses.py JOINTS_NPZ OUT_JSON

The camera clocks and poses are not calibrated, so part positions are not read from the images.
Instead, the first time a Follower gripper is held open by an object (the command closes further than
the gripper actually goes, for at least MIN_HOLD seconds) the object is between the fingers. The part
pose at that moment is taken as its starting pose: x, y from the gripper centre (end_effector_link),
yaw from the finger closing axis, in the Isaac scene frame (omx_dual_table.usdc). The arm whose
main hold ends last is taken to hold the stepped block (t1_top), the other the box (t1_bottom): in the
videos one arm sets the box down (flipping it if it lay opening down) and the other then inserts the
top from above (standing it up first if it lay on its side), so the top is let go last. Which arm
grasps first does not tell them apart: in episode 3 the right arm first moves the top, then the left
arm sets the box down, then the right arm inserts the top (checked on the wrist camera videos).
This assumes the part did not move before the grasp.

When fewer than two arms grasp (episodes 4, 6, 7: the right arm does the whole task), one_arm_parts()
tells the parts apart by chaining each arm's holds through matching release and grasp positions, and
writes per-part records to OUT_JSON['_parts'][episode] (an arm can hold both parts there). The
per-arm record of such an episode then holds the top. All of this is UNVERIFIED against the videos.

Units: m, rad. Needs only numpy.
"""
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
FPS = 30
MIN_HOLD = 0.5      # s the gripper must stay blocked
BLOCK_GAP = 0.05    # rad, command below measured gripper position
ABOVE_STOP = 0.035  # rad, measured gripper must stay this far above the arm's empty-closed stop
# Follower bases in omx_dual_table.usdc (both yawed -90 deg: base x axis -> world -y).
# The scene's prim names are mirrored against the recordings: seen along the arms' facing direction
# (world -y) the recorded left arm is on the left, which is world +x, where /World/RightFollower
# stands. Checked on episode 0 (front camera, joint1 sign while reaching the parts in the middle).
# So the recorded left arm uses the RightFollower base and vice versa.
DATA_TO_PRIM = {'left': 'RightFollower', 'right': 'LeftFollower'}
# 0.407 m apart centre to centre, as in the zip scene and consistent with the recordings (set_base_spacing.py).
PRIM_BASE = {'LeftFollower': np.array([-0.200, 0.180, 0.0]), 'RightFollower': np.array([0.207, 0.180, 0.0])}
BASES = {side: PRIM_BASE[prim] for side, prim in DATA_TO_PRIM.items()}
MAX_GRIP_Z = 0.07   # m; a blocked gripper higher than this is not picking a part off the desk
R_BASE = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
BOX_GRIP_Z, TOP_GRIP_Z = 0.015, 0.0325


def rot(axis, q):
    x, y, z = axis
    c, s, C = np.cos(q), np.sin(q), 1 - np.cos(q)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def load_chain():
    root = ET.parse(HERE / 'omx_f.urdf').getroot()
    joints = {j.get('name'): j for j in root.findall('joint')}
    chain = []
    for name in ('joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'end_effector_joint'):
        j = joints[name]
        xyz = np.array([float(v) for v in j.find('origin').get('xyz').split()])
        ax = j.find('axis')
        chain.append((xyz, None if ax is None else np.array([float(v) for v in ax.get('xyz').split()])))
    return chain


def fk(chain, q):
    """Return (position, rotation) of end_effector_link in the arm base frame."""
    R, p = np.eye(3), np.zeros(3)
    for k, (xyz, axis) in enumerate(chain):
        p = p + R @ xyz
        if axis is not None:
            R = R @ rot(axis, q[k])
    return p, R


def blocked_runs(blocked, min_len):
    """Yield the first frame of every run of True at least min_len frames long."""
    run = 0
    for f, b in enumerate(blocked):
        run = run + 1 if b else 0
        if run == min_len:
            yield f - min_len + 1


def hold_runs(state, action, k, stop):
    """(start, end) frames of each run of >= MIN_HOLD where gripper k is held open by an object."""
    g, c = state[:, 6 * k + 5], action[:, 6 * k + 5]
    b = ((g - c) > BLOCK_GAP) & (g > stop + ABOVE_STOP)
    runs, f = [], 0
    while f < len(b):
        if b[f]:
            e = f
            while e < len(b) and b[e]:
                e += 1
            if e - f >= MIN_HOLD * FPS:
                runs.append((f, e - 1))
            f = e
        else:
            f += 1
    return runs


def start_axis(chain, state, k, run):
    """Direction (world) the part's +z axis had when grasped, assuming it is +z up when released.

    Both parts end the task +z up (box opening up, top cap up and post down in the box). The part is
    rigid in the gripper between grasp and release, so its axis at the grasp is R_grasp R_release^T z.
    Snapped to up, down, or horizontal (lying on its side)."""
    g, r = run
    Rg = R_BASE @ fk(chain, state[g, 6 * k: 6 * k + 5])[1]
    Rr = R_BASE @ fk(chain, state[r, 6 * k: 6 * k + 5])[1]
    a = Rg @ Rr.T @ np.array([0.0, 0.0, 1.0])
    if a[2] > 0.7:
        return 'up', [0.0, 0.0, 1.0], a
    if a[2] < -0.7:
        return 'down', [0.0, 0.0, -1.0], a
    h = a[:2] / np.linalg.norm(a[:2])
    return 'side', [float(h[0]), float(h[1]), 0.0], a


# Episodes whose part handling was read off the videos, where the rules above go wrong:
# episode -> part -> (arm, frame of the grasp that picks the part up from its start pose).
# Episode 3 (camera4, the front view): the right arm first moves the box twice (18 s, 38 s),
# the left arm then stands it opening up (52-61 s), and only then does the right arm pick the
# stepped top, which had not moved, from its start pose (82 s) and insert it. The box keeps the
# left arm's grasp as its start pose: replay it with mimic_replay.py --idle-arm right:1700, which
# leaves out the right arm's shuffling of the box.
# Keyed by the processed dataset folder holding JOINTS_NPZ, then by episode: episode numbers are per dataset.
VIDEO_CHECKED = {'sobin3_B_recv': {3: {'t1_top': ('right', 2461)}}}

LINK_XY = 0.025    # m; a grasp this close to an earlier release of the same arm picks up the same part
BOX_MATCH_XY = 0.025  # m; the box's last release must be this close to where the top is released


def one_arm_parts(chain, st, ac, stop):
    """Both parts of an episode in which fewer than two arms grasp (one arm may do the whole task).

    Every hold of each arm (grasped no higher than MAX_GRIP_Z) is chained to a later hold of the same
    arm that grasps within LINK_XY of where it released: a part set down and picked up again. The
    chain ending in the longest hold is the top (it is stood up and inserted, the longest hold in all
    episodes where both arms grasp). The box is the other chain whose last release is within
    BOX_MATCH_XY of the top's last release (the top goes onto the box). If no chain qualifies the
    box was not moved: it is taken to stand +z up under the top's release (UNVERIFIED). The start
    axis is chained over the holds, assuming the part does not turn between them. Holds in no
    part's chain are listed as unexplained."""
    def tip(side, q):
        p, R = fk(chain, q)
        return BASES[side] + R_BASE @ p, R_BASE @ R

    holds = []
    for k, side in enumerate(('left', 'right')):
        for g, r in hold_runs(st, ac, k, stop[k]):
            pg, Rg = tip(side, st[g, 6 * k: 6 * k + 5])
            if pg[2] > MAX_GRIP_Z:
                continue
            pr, Rr = tip(side, st[r, 6 * k: 6 * k + 5])
            holds.append({'side': side, 'k': k, 'g': g, 'r': r, 'pg': pg, 'pr': pr, 'Rg': Rg, 'Rr': Rr})
    if not holds:
        moving = [s for k, s in enumerate(('left', 'right')) if np.ptp(st[:, 6 * k: 6 * k + 5], axis=0).max() > 0.2]
        return {'t1_bottom': None, 't1_top': None,
                'note': 'no grasp found; arms with joint motion over 0.2 rad: ' + (', '.join(moving) or 'none')}
    holds.sort(key=lambda h: h['g'])
    chains = []
    for h in holds:
        prev = [c for c in chains if c[-1]['side'] == h['side'] and c[-1]['r'] < h['g']
                and np.linalg.norm(c[-1]['pr'][:2] - h['pg'][:2]) < LINK_XY]
        if prev:
            min(prev, key=lambda c: np.linalg.norm(c[-1]['pr'][:2] - h['pg'][:2])).append(h)
        else:
            chains.append([h])

    def record(c, conf, note):
        first, k = c[0], c[0]['k']
        a = np.array([0.0, 0.0, 1.0])
        for h in reversed(c):  # axis at each grasp from the axis at its release, back to the first
            a = h['Rg'] @ h['Rr'].T @ a
        if a[2] > 0.7:
            kind, axis = 'up', [0.0, 0.0, 1.0]
        elif a[2] < -0.7:
            kind, axis = 'down', [0.0, 0.0, -1.0]
        else:
            hz = a[:2] / np.linalg.norm(a[:2])
            kind, axis = 'side', [float(hz[0]), float(hz[1]), 0.0]
        jaw = first['Rg'][:, 1]
        main = max(c, key=lambda h: h['r'] - h['g'])
        return {'arm': first['side'], 'frame': int(first['g']), 'time_s': round(first['g'] / FPS, 2),
                'grip_centre': [round(float(v), 4) for v in first['pg']],
                'yaw_rad': round(float(np.arctan2(jaw[1], jaw[0])) % (np.pi / 2), 4),
                'gripper_state': round(float(st[first['g'], 6 * k + 5]), 3),
                'gripper_cmd': round(float(ac[first['g'], 6 * k + 5]), 3),
                'main_hold_frames': [int(main['g']), int(main['r'])],
                'holds': [[int(h['g']), int(h['r'])] for h in c],
                'start_axis_kind': kind, 'start_axis': [round(v, 4) for v in axis],
                'start_axis_raw': [round(float(v), 3) for v in a], 'regrasped': len(c) > 1,
                'confidence': conf, 'note': note}

    top = max(chains, key=lambda c: max(h['r'] - h['g'] for h in c))
    end = top[-1]['pr']
    cands = [c for c in chains if c is not top and c[-1]['r'] < top[-1]['g']
             and np.linalg.norm(c[-1]['pr'][:2] - end[:2]) < BOX_MATCH_XY]
    box = min(cands, key=lambda c: np.linalg.norm(c[-1]['pr'][:2] - end[:2])) if cands else None
    used = top + (box or [])
    extra = [[h['side'], int(h['g']), int(h['r'])] for h in holds if not any(h is u for u in used)]
    out = {'t1_top': record(top, 'medium', 'longest hold chain; UNVERIFIED against video'),
           'unexplained_holds': extra}
    if box:
        out['t1_bottom'] = record(box, 'medium', 'last release {:.1f} mm from the top release; UNVERIFIED against video'.format(
            1000 * np.linalg.norm(box[-1]['pr'][:2] - end[:2])))
    else:
        jaw = top[-1]['Rr'][:, 1]
        out['t1_bottom'] = {'arm': None, 'frame': None, 'time_s': None,
                            'grip_centre': [round(float(end[0]), 4), round(float(end[1]), 4), BOX_GRIP_Z],
                            'yaw_rad': round(float(np.arctan2(jaw[1], jaw[0])) % (np.pi / 2), 4),
                            'main_hold_frames': None, 'holds': [],
                            'start_axis_kind': 'up', 'start_axis': [0.0, 0.0, 1.0], 'regrasped': False,
                            'confidence': 'low',
                            'note': 'UNVERIFIED: no arm grasps the box; assumed standing +z up where the top is '
                                    'released, yaw from the top-holding gripper at release'}
    return out


def main():
    data = np.load(sys.argv[1])
    chain = load_chain()
    # Empty-closed stop per arm: the lowest gripper position reached anywhere in the data.
    stop = {k: float(np.percentile(data['state'][:, 6 * k + 5], 0.5)) for k in (0, 1)}
    out = {'_empty_closed_stop_rad': {'left': round(stop[0], 3), 'right': round(stop[1], 3)},
           '_frame': 'omx_dual_table.usdc world (m, rad); recorded left arm placed at /World/' + DATA_TO_PRIM['left']}
    for ep in np.unique(data['episode']):
        m = data['episode'] == ep
        st, ac = data['state'][m], data['action'][m]
        res = {}
        for k, side in enumerate(('left', 'right')):
            g_state, g_cmd = st[:, 6 * k + 5], ac[:, 6 * k + 5]
            blocked = ((g_state - g_cmd) > BLOCK_GAP) & (g_state > stop[k] + ABOVE_STOP)
            res[side] = None
            for start in blocked_runs(blocked, int(MIN_HOLD * FPS)):
                p, R = fk(chain, st[start, 6 * k: 6 * k + 5])
                pw = BASES[side] + R_BASE @ p
                if pw[2] > MAX_GRIP_Z:
                    continue
                jaw = R_BASE @ R[:, 1]  # finger closing axis (link5 y) in world
                yaw = float(np.arctan2(jaw[1], jaw[0])) % (np.pi / 2)  # square parts: 90 deg symmetric
                res[side] = {'frame': int(start), 'time_s': round(start / FPS, 2),
                             'grip_centre': [round(float(v), 4) for v in pw], 'yaw_rad': round(yaw, 4),
                             'gripper_state': round(float(g_state[start]), 3),
                             'gripper_cmd': round(float(g_cmd[start]), 3)}
                break
        found = [s for s in res if res[s]]
        main_runs, n_runs = {}, {}
        for s in found:
            # Main hold of the part: the arm's longest hold from the first grasp on. Its grasp and
            # release give the part's start orientation and the task segments.
            k = ('left', 'right').index(s)
            runs = [r for r in hold_runs(st, ac, k, stop[k]) if r[0] >= res[s]['frame']]
            main_runs[s] = max(runs, key=lambda r: r[1] - r[0])
            n_runs[s] = len(runs)
        # One arm sets the box (t1_bottom) down; the other then brings the top (t1_top) and inserts it
        # from above, so the top's main hold ends last. Which arm does which varies per episode.
        found.sort(key=lambda s: main_runs[s][1])
        for i, s in enumerate(found):
            res[s]['part'] = 't1_bottom' if i == 0 and len(found) == 2 else ('t1_top' if len(found) == 2 else 'unknown')
            k = ('left', 'right').index(s)
            main_run, runs = main_runs[s], [None] * n_runs[s]
            kind, axis, raw = start_axis(chain, st, k, main_run)
            res[s].update({'main_hold_frames': [int(main_run[0]), int(main_run[1])],
                           'start_axis_kind': kind, 'start_axis': [round(v, 4) for v in axis],
                           'start_axis_raw': [round(float(v), 3) for v in raw],
                           'regrasped': len(runs) > 1})
        for part, (arm, f) in VIDEO_CHECKED.get(Path(sys.argv[1]).resolve().parent.name, {}).get(int(ep), {}).items():
            # Start pose from the grasp seen on video. The record stays under the arm that holds the
            # part in its main hold; 'start_from' says which arm and frame the start pose comes from.
            owner = next(s for s in found if res[s]['part'] == part)
            k = ('left', 'right').index(arm)
            p, R = fk(chain, st[f, 6 * k: 6 * k + 5])
            pw = BASES[arm] + R_BASE @ p
            jaw = R_BASE @ R[:, 1]
            res[owner].update({'grip_centre': [round(float(v), 4) for v in pw],
                               'yaw_rad': round(float(np.arctan2(jaw[1], jaw[0])) % (np.pi / 2), 4),
                               'start_from': {'arm': arm, 'frame': f, 'source': 'video (camera4)'}})
            if owner == arm:  # the owner's earlier holds were of the other part
                runs = [r for r in hold_runs(st, ac, k, stop[k]) if r[0] >= f]
                res[owner].update({'frame': int(f), 'time_s': round(f / FPS, 2),
                                   'gripper_state': round(float(st[f, 6 * k + 5]), 3),
                                   'gripper_cmd': round(float(ac[f, 6 * k + 5]), 3), 'regrasped': len(runs) > 1})
        if len(found) < 2:
            # Fewer than two arms grasp: one arm may handle both parts. Per-part results go to
            # out['_parts'][ep] (an arm can hold both, which the per-arm records below cannot express).
            parts = one_arm_parts(chain, st, ac, stop)
            out.setdefault('_parts', {})[str(int(ep))] = parts
            res = {'left': None, 'right': None}
            for name in ('t1_top', 't1_bottom'):  # the top first: it decides the arm's record
                p = parts.get(name)
                if isinstance(p, dict) and p.get('arm') and res[p['arm']] is None:
                    res[p['arm']] = {k: v for k, v in p.items() if k != 'arm'} | {'part': name}
        out[str(int(ep))] = res
    Path(sys.argv[2]).write_text(json.dumps(out, indent=1))
    for ep, r in out.items():
        if ep.startswith('_'):
            print(ep, r)
            continue
        print(ep, {s: (v['part'], v['time_s'], v['grip_centre'], v.get('start_axis_kind'), v.get('start_axis')) if v else None
                   for s, v in r.items()})


if __name__ == '__main__':
    main()
