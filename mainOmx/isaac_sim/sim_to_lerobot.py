"""Turn validated Isaac runs into a LeRobot v3.0 dataset shaped like the real OMX Dual data.

Run with a Python that has LeRobot 0.6.1 (the training image), e.g. from the repo root:

    docker run --rm -v "$PWD":/repo -w /repo --entrypoint python robotis/lerobot-zenoh:1.4.2-amd64 \
        mainOmx/isaac_sim/sim_to_lerobot.py --name omx_dual_sim_aug_v1 --images rendered

Input: mainOmx/data/sim_aug/validated/manifest.csv with the columns
    episode, cond_id, path, commit, success, end_dxy_m, validated_at_kst
where path is a runNNN.npz written by mimic_replay.py (absolute, or relative to the manifest file).
Only rows with success true whose npz also says success are used.

Mapping, same names and order as lerobot/omx_dual_sobin3_B_recv (observation.state and action,
12 values: left.joint1..5, left.gripper_joint_1, right.joint1..5, right.gripper_joint_1, rad):
    sim_state (simulated Follower joints) -> observation.state
    command   (joint targets sent each frame) -> action
Both are 30 Hz, the dataset's fps. task is "task_sobin_03" and subtask_index 0, as in the real data.

Images (--images):
    rendered  read camera1..4 from <run>.cameras/cameraK.avi written by render_sim_cameras.py
              (640x480, one frame per run frame). Required to train or co-train SmolVLA, whose
              features include the 4 cameras.
    none      write state/action only. Such a dataset has fewer features than the real one and
              cannot be merged with it; it is for checking the conversion.

The dataset goes to OUT_ROOT/NAME (default OUT_ROOT mainOmx/data/sim_aug/lerobot). An existing
folder is never overwritten. sim_provenance.json next to meta/ lists every source run with its
SHA-256, commit and manifest row.
"""
import argparse
import csv
import datetime
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
NAMES = ['left.joint1', 'left.joint2', 'left.joint3', 'left.joint4', 'left.joint5', 'left.gripper_joint_1',
         'right.joint1', 'right.joint2', 'right.joint3', 'right.joint4', 'right.joint5', 'right.gripper_joint_1']
CAMERAS = ['camera1', 'camera2', 'camera3', 'camera4']
FPS = 30
H, W = 480, 640
TASK = 'task_sobin_03'
COLUMNS = ['episode', 'cond_id', 'path', 'commit', 'success', 'end_dxy_m', 'validated_at_kst']


def features(images):
    f = {
        'observation.state': {'dtype': 'float32', 'shape': (12,), 'names': NAMES},
        'action': {'dtype': 'float32', 'shape': (12,), 'names': NAMES},
        'subtask_index': {'dtype': 'int64', 'shape': (1,), 'names': None},
    }
    if images:
        for c in CAMERAS:
            # Same shape and names as the real dataset's meta/info.json (frames may be given HWC).
            f[f'observation.images.rgb.{c}'] = {'dtype': 'video', 'shape': (3, H, W),
                                                'names': ['channels', 'height', 'width']}
    return f


def truthy(v):
    return str(v).strip().lower() in ('1', 'true', 'yes', 't')


def read_manifest(path):
    with open(path, newline='') as fh:
        rows = list(csv.DictReader(fh))
    if rows and set(COLUMNS) - set(rows[0]):
        raise SystemExit(f'{path}: missing columns {sorted(set(COLUMNS) - set(rows[0]))}')
    return rows


def load_run(row, manifest_dir):
    p = Path(row['path'])
    p = p if p.is_absolute() else (manifest_dir / p)
    if not p.is_file():
        raise SystemExit(f'run file not found: {p}')
    d = np.load(p)
    for k in ('command', 'sim_state', 'names', 'success'):
        if k not in d.files:
            raise SystemExit(f'{p}: no {k}')
    if [str(n) for n in d['names']] != NAMES:
        raise SystemExit(f'{p}: joint names {list(d["names"])} differ from the real dataset')
    st, ac = d['sim_state'].astype(np.float32), d['command'].astype(np.float32)
    if st.shape != ac.shape or st.ndim != 2 or st.shape[1] != 12 or len(st) < 2:
        raise SystemExit(f'{p}: bad shapes state {st.shape} action {ac.shape}')
    if not (np.isfinite(st).all() and np.isfinite(ac).all()):
        raise SystemExit(f'{p}: non-finite values')
    return p, d, st, ac


def read_video(path, n):
    """All frames of a rendered camera video as RGB uint8 (n, H, W, 3)."""
    import av
    frames = []
    with av.open(str(path)) as c:
        for fr in c.decode(video=0):
            frames.append(fr.to_ndarray(format='rgb24'))
    if len(frames) != n:
        raise SystemExit(f'{path}: {len(frames)} frames, run has {n}')
    a = np.stack(frames)
    if a.shape[1:] != (H, W, 3):
        raise SystemExit(f'{path}: frame size {a.shape[1:]}, expected {(H, W, 3)}')
    return a


def rel(p):
    """Path relative to the repo when inside it (no personal absolute paths in provenance)."""
    p = Path(p).resolve()
    try:
        return str(p.relative_to(REPO))
    except ValueError:
        return p.name


def sha256(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--manifest', default=str(REPO / 'mainOmx/data/sim_aug/validated/manifest.csv'))
    ap.add_argument('--out-root', default=str(REPO / 'mainOmx/data/sim_aug/lerobot'))
    ap.add_argument('--name', required=True, help='dataset folder name, e.g. omx_dual_sim_aug_v1')
    ap.add_argument('--images', choices=('rendered', 'none'), required=True)
    ap.add_argument('--task', default=TASK)
    ap.add_argument('--dry-run', action='store_true', help='check the manifest and runs, write nothing')
    a = ap.parse_args()

    manifest = Path(a.manifest).resolve()
    rows = [r for r in read_manifest(manifest) if truthy(r['success'])]
    if not rows:
        raise SystemExit(f'{manifest}: no rows with success true')
    runs = []
    for r in rows:
        p, d, st, ac = load_run(r, manifest.parent)
        if not bool(d['success']):
            raise SystemExit(f'{p}: manifest says success but the run file does not')
        cams = None
        if a.images == 'rendered':
            cdir = p.with_suffix('.cameras')
            cams = {c: cdir / f'{c}.avi' for c in CAMERAS}
            missing = [str(v) for v in cams.values() if not v.is_file()]
            if missing:
                raise SystemExit(f'missing rendered videos (run render_sim_cameras.py first): {missing}')
        runs.append((r, p, st, ac, cams))
    print(f'{len(runs)} runs, {sum(len(x[2]) for x in runs)} frames')
    if a.dry_run:
        return

    out = Path(a.out_root).resolve() / a.name
    if out.exists():
        raise SystemExit(f'{out} exists; choose another --name')
    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    # h264 yuv420p like the real dataset (LeRobot's default is AV1), so both can be loaded together.
    ds = LeRobotDataset.create(repo_id=f'local/{a.name}', fps=FPS, features=features(a.images == 'rendered'),
                               root=out, robot_type='omx_dual', use_videos=True,
                               rgb_encoder=RGBEncoderConfig(vcodec='h264', pix_fmt='yuv420p'))
    prov = []
    for i, (r, p, st, ac, cams) in enumerate(runs):
        imgs = {c: read_video(v, len(st)) for c, v in cams.items()} if cams else {}
        for f in range(len(st)):
            frame = {'observation.state': st[f], 'action': ac[f],
                     'subtask_index': np.array([0], dtype=np.int64), 'task': a.task}
            for c, arr in imgs.items():
                frame[f'observation.images.rgb.{c}'] = arr[f]
            ds.add_frame(frame)
        ds.save_episode()
        prov.append({'dataset_episode': i, 'source_episode': int(r['episode']), 'cond_id': r['cond_id'],
                     'run': rel(p), 'run_sha256': sha256(p), 'commit': r['commit'],
                     'end_dxy_m': float(r['end_dxy_m']), 'validated_at_kst': r['validated_at_kst'],
                     'frames': len(st), 'cameras': {c: sha256(v) for c, v in cams.items()} if cams else None})
        print(f'episode {i}: source ep {r["episode"]} cond {r["cond_id"]}, {len(st)} frames', flush=True)
    ds.finalize()
    kst = datetime.timezone(datetime.timedelta(hours=9))
    (out / 'sim_provenance.json').write_text(json.dumps({
        'created_kst': datetime.datetime.now(kst).isoformat(timespec='seconds'),
        'manifest': rel(manifest), 'manifest_sha256': sha256(manifest), 'images': a.images,
        'task': a.task, 'episodes': prov}, indent=1, ensure_ascii=False))
    print(f'wrote {out}')


if __name__ == '__main__':
    sys.exit(main())
