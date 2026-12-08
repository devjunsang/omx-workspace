"""Render camera1..4 for a mimic_replay.py run by replaying it kinematically (no physics stepping).

    ~/isaacsim/python.sh mainOmx/isaac_sim/render_sim_cameras.py RUN_NPZ [--cam-config CAMS_JSON] [--gui]

For RUN_NPZ = .../run000.npz it writes .../run000.cameras/camera1.avi .. camera4.avi (640x480,
30 fps, Motion-JPEG, one frame per run frame) and render_meta.json, which sim_to_lerobot.py
--images rendered reads. Each frame sets both arms' joints from the run's sim_state (gripper_joint_2
follows gripper_joint_1 * -1 as in the scene) and both parts' poses from t1_bottom / t1_top, then
renders without advancing physics.

Cameras, as in the real recordings (Docs/devjunsang/ISAAC_HANDOFF.md):
    camera1, camera2  wrist cameras, fixed to an arm's link5 (the gripper is in view)
    camera3, camera4  table cameras, fixed in the world (camera3 faces the arms from the front)
ALL camera parameters below are UNVERIFIED: the recorded camera_info (Task_3 ep 5) has zero K/P,
so the intrinsics are unknown, the wrist mounts are not measured, which arm carries camera1 is
assumed, and the table camera poses are rough guesses. Override them with --cam-config, a JSON
with the same keys as DEFAULT_CAMS. Compare renders with the real videos before training on them.

Calibration: the per-arm base height correction must equal the run's; it is read from report.json
next to RUN_NPZ (base_dz_m) when present, else --base-dz.
"""
import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import numpy as np  # noqa: E402
import reconstruct_part_poses as rp  # noqa: E402

ARM = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1']
W, H, FPS = 640, 480, 30
# UNVERIFIED defaults. parent: 'world' or a data arm ('left'/'right', see rp.DATA_TO_PRIM) whose link5
# carries the camera. pos (m) is in the parent frame. Orientation: 'quat' (w, x, y, z) in the parent
# frame with USD camera axes (looks along -Z, +Y up), or for world cameras 'look_at' (world point, m).
# focal_length and horizontal_aperture in mm (USD units); 1.93 / 2.65 is about 69 deg horizontal FOV.
DEFAULT_CAMS = {
    'camera1': {'parent': 'left', 'pos': [0.03, 0.0, 0.04], 'quat': [0.5, 0.5, -0.5, -0.5],
                'focal_length': 1.93, 'horizontal_aperture': 2.65},
    'camera2': {'parent': 'right', 'pos': [0.03, 0.0, 0.04], 'quat': [0.5, 0.5, -0.5, -0.5],
                'focal_length': 1.93, 'horizontal_aperture': 2.65},
    'camera3': {'parent': 'world', 'pos': [0.0, -0.45, 0.35], 'look_at': [0.0, 0.05, 0.0],
                'focal_length': 1.93, 'horizontal_aperture': 2.65},
    'camera4': {'parent': 'world', 'pos': [-0.45, -0.10, 0.40], 'look_at': [0.0, 0.05, 0.0],
                'focal_length': 1.93, 'horizontal_aperture': 2.65},
}


def look_at_quat(pos, target, up=(0.0, 0.0, 1.0)):
    """(w, x, y, z) that points a USD camera (-Z forward, +Y up) at pos toward target, world +Z up."""
    fwd = np.asarray(target, float) - np.asarray(pos, float)
    fwd /= np.linalg.norm(fwd)
    right = np.cross(fwd, up)
    right /= np.linalg.norm(right)
    cam_up = np.cross(right, fwd)
    R = np.column_stack([right, cam_up, -fwd])  # camera x, y, z axes in the world
    w = np.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return np.array([w, x, y, z])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run', help='runNNN.npz from mimic_replay.py')
    ap.add_argument('--cam-config', help='JSON overriding DEFAULT_CAMS (UNVERIFIED defaults)')
    ap.add_argument('--base-dz', default='-0.012,-0.03', help='used only when report.json has no base_dz_m')
    ap.add_argument('--gui', action='store_true')
    ap.add_argument('--overwrite', action='store_true')
    a = ap.parse_args()

    run = Path(a.run).resolve()
    out = run.with_suffix('.cameras')
    if out.exists() and not a.overwrite:
        raise SystemExit(f'{out} exists (use --overwrite)')
    d = np.load(run)
    st, names = d['sim_state'].astype(float), [str(n) for n in d['names']]
    n = len(st)
    cams = json.loads(json.dumps(DEFAULT_CAMS))
    if a.cam_config:
        for k, v in json.loads(Path(a.cam_config).read_text()).items():
            cams.setdefault(k, {}).update(v)
    rep = run.parent / 'report.json'
    if rep.is_file() and 'base_dz_m' in json.loads(rep.read_text()):
        dz = json.loads(rep.read_text())['base_dz_m']
    else:
        v = [float(x) for x in a.base_dz.split(',')]
        dz = dict(zip(('left', 'right'), v * 2 if len(v) == 1 else v))

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': not a.gui, 'width': W, 'height': H})
    import cv2
    import omni.usd
    from pxr import Gf, UsdGeom
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
    from isaacsim.sensors.camera import Camera

    omni.usd.get_context().open_stage(str(HERE / 'omx_dual_table.usdc'))
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    for side, prim in rp.DATA_TO_PRIM.items():
        UsdGeom.Xformable(stage.GetPrimAtPath(f'/World/{prim}')).AddTranslateOp(
            opSuffix='calib').Set(Gf.Vec3d(0, 0, dz[side]))
    sim = SimulationContext(physics_dt=1 / 120, rendering_dt=1 / 30, stage_units_in_meters=1.0)
    arms = {s: SingleArticulation(f'/World/{rp.DATA_TO_PRIM[s]}', name=s) for s in ('left', 'right')}
    parts = {k: SingleRigidPrim(f'/World/Parts/{k}', name=k) for k in ('t1_bottom', 't1_top')}

    sensors = {}
    for name, c in cams.items():
        parent = '/World/SimCameras' if c['parent'] == 'world' else f'/World/{rp.DATA_TO_PRIM[c["parent"]]}/link5'
        path = f'{parent}/{name}'
        quat = look_at_quat(c['pos'], c['look_at']) if 'look_at' in c else np.array(c['quat'], dtype=float)
        cam = Camera(prim_path=path, resolution=(W, H))
        cam.set_local_pose(translation=np.array(c['pos'], dtype=float), orientation=quat, camera_axes='usd')
        geom = UsdGeom.Camera(stage.GetPrimAtPath(path))
        geom.GetFocalLengthAttr().Set(float(c['focal_length']))
        geom.GetHorizontalApertureAttr().Set(float(c['horizontal_aperture']))
        geom.GetVerticalApertureAttr().Set(float(c['horizontal_aperture']) * H / W)
        sensors[name] = cam

    sim.initialize_physics()
    sim.play()
    for x in (*arms.values(), *parts.values(), *sensors.values()):
        x.initialize()
    idx = {s: [arms[s].dof_names.index(j) for j in ARM] for s in arms}
    mimic = {s: arms[s].dof_names.index('gripper_joint_2') for s in arms}
    col = {s: [names.index(f'{s}.{j}') for j in ARM] for s in arms}

    out.mkdir(parents=True, exist_ok=True)
    writers = {k: cv2.VideoWriter(str(out / f'{k}.avi'), cv2.VideoWriter_fourcc(*'MJPG'), FPS, (W, H))
               for k in sensors}
    blank = 0
    for f in range(n):
        for s, art in arms.items():
            q = np.array(art.get_joint_positions(), dtype=float)
            q[idx[s]] = st[f, col[s]]
            q[mimic[s]] = -st[f, col[s][5]]
            art.set_joint_positions(q)
            art.set_joint_velocities(np.zeros(art.num_dof))
        for k, prim in parts.items():
            prim.set_world_pose(position=d[k][f, :3], orientation=d[k][f, 3:7])
        sim.render()  # draws without stepping physics, so nothing moves on its own
        sim.render()
        for k, cam in sensors.items():
            rgba = cam.get_rgba()
            if rgba is None or not np.asarray(rgba).size:
                img, blank = np.zeros((H, W, 3), np.uint8), blank + 1
            else:
                img = np.asarray(rgba)[:, :, :3].astype(np.uint8)
            writers[k].write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    for w in writers.values():
        w.release()
    (out / 'render_meta.json').write_text(json.dumps({
        'run': run.name, 'frames': n, 'fps': FPS, 'width': W, 'height': H, 'base_dz_m': dz,
        'cameras': cams, 'blank_frames': blank, 'note': 'camera parameters UNVERIFIED'}, indent=1))
    print(json.dumps({'out': out.name, 'frames': n, 'blank_frames': blank}), flush=True)
    sim.stop()
    app.close()


if __name__ == '__main__':
    main()
