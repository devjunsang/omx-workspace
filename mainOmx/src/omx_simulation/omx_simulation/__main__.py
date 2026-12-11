"""Command-line entry points for the standalone OMX twin."""
import argparse
import json
import math
from pathlib import Path
from secrets import randbits

from .block_layouts import layout_config, LAYOUTS
from .scene import DESCRIPTION, PACKAGE, read_config, Simulation


def write_json(path, obj):
    """Create a report while protecting earlier runs from accidental overwrites."""
    with Path(path).open('x') as file:
        json.dump(obj, file, ensure_ascii=False, allow_nan=False, indent=2)
        file.write('\n')


def _source(parser):
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--mcap', type=Path)
    source.add_argument('--lerobot', type=Path)
    parser.add_argument('--episode', type=int, default=0)
    parser.add_argument('--arrow-python')


def _scene(parser, *, layouts=False):
    if layouts:
        selection = parser.add_mutually_exclusive_group()
        selection.add_argument('--block-layout', choices=LAYOUTS,
                               help='Calibrated layout: 1 right, 2 left, 3 randomized')
        selection.add_argument('--recorded-layout', metavar='TASK:EPISODE',
                               help='Start block poses measured in a recording, e.g. Task_7:12')
        parser.add_argument('--layout-seed', type=int, help='Repeat a randomized layout')
    else:
        selection = parser
    selection.add_argument('--config', type=Path, default=PACKAGE / 'configs/scene.json')
    parser.add_argument('--description', type=Path, default=DESCRIPTION)
    parser.add_argument('--texture', type=Path)
    parser.add_argument('--calibration-scene', action='store_true')


def _joint_offsets(path):
    """Read simulation-only joint offsets, either flat or from a touch-solve report."""
    if path is None:
        return None
    data = json.loads(Path(path).read_text())
    data = data.get('offsets_file', data)
    from .joints import CHANNELS
    unknown = set(data) - set(CHANNELS)
    if unknown or not all(math.isfinite(v) for v in data.values()):
        raise ValueError(f'Invalid joint offsets: {sorted(unknown)}')
    return {k: float(v) for k, v in data.items()}


def parser():
    """Collect local input paths and mode-specific options."""
    root = argparse.ArgumentParser(prog='python -m omx_simulation')
    commands = root.add_subparsers(dest='command', required=True)
    for command in ('replay', 'viewer'):
        p = commands.add_parser(command)
        _source(p)
        _scene(p, layouts=True)
        p.add_argument('--mode', choices=('state', 'action_qpos', 'action'), default='state')
        p.add_argument('--speed', type=float, default=1.0)
        if command == 'viewer':
            p.add_argument('--studio-controls', action='store_true', help=argparse.SUPPRESS)
            p.add_argument('--camera-preview', type=Path, help=argparse.SUPPRESS)
        if command == 'replay':
            target = p.add_mutually_exclusive_group(required=True)
            target.add_argument('--output', type=Path)
            target.add_argument('--video-file', type=Path, help='Save one selected MP4')
            p.add_argument('--camera', action='append')
            p.add_argument('--fps', type=int, default=20)
            p.add_argument('--width', type=int, default=640)
            p.add_argument('--height', type=int, default=480)
            p.add_argument('--clip-s', type=float)
            p.add_argument('--compare', type=Path,
                           help='JSON mapping from simulated camera to exact LeRobot video key')
    commands.add_parser('studio', help='Open the local simulation desktop app')
    p = commands.add_parser('rl', help='Train a replay-assisted residual in MuJoCo')
    _source(p)
    _scene(p, layouts=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--hz', type=float, default=20)
    p.add_argument('--steps', type=int, default=100)
    p.add_argument('--iterations', type=int, default=12)
    p.add_argument('--candidates', type=int, default=16)
    p.add_argument('--limit-rad', type=float, default=0.15)
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--video-output', type=Path)
    p = commands.add_parser('calibrate')
    _scene(p)
    p.add_argument('episode', type=Path)
    p.add_argument('--stride', type=int, default=10)
    p.add_argument('--arrow-python')
    p.add_argument('--intrinsics', type=Path,
                   help='Per-camera independently verified K and D JSON')
    p.add_argument('--output', type=Path, required=True)
    p = commands.add_parser('fk')
    _scene(p)
    p.add_argument('--urdf', type=Path, action='append', required=True)
    p.add_argument('--output', type=Path, required=True)
    p = commands.add_parser('reproduce',
                            help='Compare state, action_qpos and action replay of one MCAP')
    _scene(p)
    p.add_argument('episode', type=Path, help='Recorded MCAP episode folder')
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--side', choices=('left', 'right'), default='right')
    p.add_argument('--rate-hz', type=float, default=50.0)
    p.add_argument('--arrow-python', help='Python with PyArrow for camera timestamp sidecars')
    p.add_argument('--camera-timestamps', type=Path,
                   help='JSON already exported from the sidecars: {"cameraN_timestamps.parquet":'
                        ' {"recv_ns": [...], "header_stamp_ns": [...]}}')
    p.add_argument('--joint-offsets', type=Path,
                   help='JSON {"right.joint2": rad, ...} added to the simulated pose only')
    p = commands.add_parser('touch-plan', help='Guidance poses for manual plane touches')
    _scene(p)
    p.add_argument('--side', choices=('left', 'right'), action='append')
    p.add_argument('--surface-z', type=float, help='World Z of the touched surface [m]')
    p.add_argument('--output', type=Path, required=True)
    p = commands.add_parser('touch-solve', help='Joint offsets from a recorded touch session')
    _scene(p)
    p.add_argument('episodes', type=Path, nargs='+', help='Recorded MCAP episode folders')
    p.add_argument('--side', choices=('left', 'right'), required=True)
    p.add_argument('--surface-z', type=float, help='World Z of the touched surface [m]')
    p.add_argument('--free-surface', action='store_true',
                   help='Estimate the surface height together with the offsets')
    p.add_argument('--min-hold-s', type=float, default=1.0)
    p.add_argument('--max-height-m', type=float, default=0.06,
                   help='Ignore holds whose nominal lowest point is higher than this')
    p.add_argument('--output', type=Path, required=True)
    p = commands.add_parser('texture')
    p.add_argument('photo', type=Path)
    p.add_argument('--color-reference', type=Path)
    p.add_argument('--reference-roi', type=float, nargs=4)
    p.add_argument('output', type=Path)
    p = commands.add_parser('act')
    _scene(p, layouts=True)
    source = p.add_mutually_exclusive_group(required=True)
    source.add_argument('--checkpoint', type=Path)
    source.add_argument('--worker-command', type=Path)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--device', default='cpu')
    duration = p.add_mutually_exclusive_group()
    duration.add_argument('--frames', type=int)
    duration.add_argument('--duration-s', type=float, help='Closed-loop simulation duration')
    p.add_argument('--live', action='store_true', help='Show the live MuJoCo viewer')
    p.add_argument('--stop-on-stdin-close', action='store_true', help=argparse.SUPPRESS)
    p.add_argument('--camera-preview', type=Path, help=argparse.SUPPRESS)
    p.add_argument('--lerobot', type=Path)
    p.add_argument('--episode', type=int, default=0)
    p.add_argument('--arrow-python')
    p.add_argument('--cameras', type=Path)
    p.add_argument('--hz', type=float)
    initial = p.add_mutually_exclusive_group()
    initial.add_argument('--initial-dataset', type=Path)
    initial.add_argument('--initial-mcap', type=Path)
    p.add_argument('--video-output', type=Path)
    return root


def _act(args, policy, config, offline, closed_loop, read_lerobot):
    if args.lerobot:
        if (args.cameras or args.hz is not None or args.initial_dataset or args.initial_mcap
                or args.video_output or args.live or args.duration_s is not None
                or args.stop_on_stdin_close or args.camera_preview or args.block_layout
                or args.recorded_layout):
            raise ValueError('Offline ACT uses the recorded dataset timing and cameras')
        ep, videos = read_lerobot(args.lerobot, args.episode, args.arrow_python)
        return offline(policy, ep.state.time - ep.begin, ep.state.values,
                       ep.action.values, videos, 1 if args.frames is None else args.frames)
    if args.hz is None or not math.isfinite(args.hz) or args.hz <= 0:
        raise ValueError('Closed-loop ACT requires positive --hz')
    frames = 1 if args.frames is None else args.frames
    if args.duration_s is not None:
        ticks = args.duration_s * args.hz
        if not math.isfinite(ticks) or ticks <= 0:
            raise ValueError('Simulation duration must be positive and finite')
        frames = math.ceil(ticks)
    from .replay import joint_mapping
    sim = Simulation(args.description, config, args.calibration_scene, args.texture)
    to_sim, _ = joint_mapping(config.get('replay_calibration'))
    if args.initial_dataset:
        ep, _ = read_lerobot(args.initial_dataset, args.episode, args.arrow_python)
        sim.reset(to_sim(ep.state.at(ep.begin)))
    elif args.initial_mcap:
        from .recordings import read_mcap
        ep, _ = read_mcap(args.initial_mcap)
        sim.reset(to_sim(ep.state.at(ep.begin)))
    cameras = json.loads((args.cameras or PACKAGE / 'configs/recorded_cameras.json').read_text())
    if args.cameras is None:
        cameras = {name: cameras[name] for name in policy.cameras if name in cameras}
    stop_requested = None
    if args.stop_on_stdin_close:
        import select
        import sys

        def stdin_closed():
            # Studio holds this pipe open and sends no data.
            return bool(select.select([sys.stdin], [], [], 0)[0])

        stop_requested = stdin_closed
    return closed_loop(policy, sim, cameras, args.hz, frames, args.video_output,
                       live=args.live, stop_requested=stop_requested,
                       preview_directory=args.camera_preview)


def run(args):
    """Execute one mode without starting any ROS graph participants."""
    import numpy as np
    from .recordings import read_lerobot, read_mcap

    command = args.command
    if command == 'studio':
        from .studio import open_studio
        open_studio()
        return
    if command == 'texture':
        from .calibration import texture_from_photo
        write_json(args.output / 'texture.json', texture_from_photo(
            args.photo, args.output, args.color_reference, args.reference_roi))
        return
    layout = getattr(args, 'block_layout', None)
    seed = getattr(args, 'layout_seed', None)
    if seed is not None and layout != '3':
        raise ValueError('--layout-seed requires --block-layout 3')
    recorded = getattr(args, 'recorded_layout', None)
    if recorded:
        from .block_layouts import recorded_layout_config
        config = recorded_layout_config(recorded)
        positions = {part: pose['xy_m'] for part, pose in config['parts'].items()}
        print(f'Recorded block layout {recorded}, World XY (m): {positions}', flush=True)
    elif layout:
        if layout == '3' and seed is None:
            seed = randbits(64)
        config = layout_config(layout, seed)
        positions = {part: pose['xy_m'] for part, pose in config['parts'].items()}
        print(f'Block layout {layout}, World XY (m): {positions}'
              + (f', seed={seed}' if seed is not None else ''), flush=True)
    else:
        config = read_config(args.config)
    if command == 'act':
        from .policy import ActPolicy, closed_loop, offline
        from contextlib import ExitStack
        from .act_worker import start_worker

        with ExitStack() as stack:
            policy = (stack.enter_context(start_worker(args.worker_command)) if args.worker_command
                      else ActPolicy(args.checkpoint, args.device))
            result = _act(args, policy, config, offline, closed_loop, read_lerobot)
        write_json(args.output, result)
        return

    sim = Simulation(args.description, config, args.calibration_scene, args.texture)
    if command == 'reproduce':
        from .recordings import read_arrow
        from .reproduction import reproduce
        ep, stats = read_mcap(args.episode)
        videos = next(iter(sorted(args.episode.glob('videos/*/'))), None)
        times = headers = None
        if args.camera_timestamps or args.arrow_python is not None or videos is not None:
            tables = (json.loads(args.camera_timestamps.read_text()) if args.camera_timestamps
                      else None)
            times, headers = {}, {}
            for path in sorted(videos.glob('camera*_timestamps.parquet')) if videos else []:
                if tables is not None:
                    table = tables[path.name]
                else:
                    try:
                        table = read_arrow('camera', path, 0, args.arrow_python)
                    except ImportError:
                        times = headers = None
                        print('PyArrow unavailable: camera comparison skipped', flush=True)
                        break
                camera = path.name.removesuffix('_timestamps.parquet')
                times[camera] = (np.asarray(table['recv_ns'], np.int64) - ep.origin_ns) / 1e9
                headers[camera] = ((np.asarray(table['header_stamp_ns'], np.int64)
                                    - ep.origin_ns) / 1e9)
        mapping = {'camera1': 'wrist_left', 'camera2': 'wrist_right',
                   'camera3': 'camera3', 'camera4': 'camera4'}
        mapping = {real: simulated for real, simulated in mapping.items()
                   if times and real in times
                   and not (simulated.startswith('wrist_') and simulated != f'wrist_{args.side}')}
        reproduce(sim, ep, args.output, side=args.side, rate_hz=args.rate_hz,
                  camera_times=times, camera_headers=headers, videos=videos, mapping=mapping,
                  source={'episode': str(args.episode.name), 'parent': args.episode.parent.name,
                          'origin_ns': ep.origin_ns, 'topics': stats['topics'],
                          'original_joint_order': stats['original_joint_order']},
                  joint_offsets=_joint_offsets(args.joint_offsets))
        print(f'Saved reproduction report: {args.output}', flush=True)
    elif command == 'touch-plan':
        from .touch_calibration import plan, write_plan
        for side in args.side or ['right', 'left']:
            write_plan(sim, plan(sim, side, surface_z=args.surface_z), args.output / side)
            print(f'Saved touch plan: {args.output / side}', flush=True)
    elif command == 'touch-solve':
        from .touch_calibration import detect_touches, solve
        touches, sources = [], []
        for episode in args.episodes:
            ep, stats = read_mcap(episode)
            found = detect_touches(sim, ep, args.side, min_hold_s=args.min_hold_s,
                                   max_height_m=args.max_height_m)
            for touch in found:
                touch['episode'] = f'{episode.parent.name}/{episode.name}'
            touches += found
            sources.append({'episode': episode.name, 'parent': episode.parent.name,
                            'origin_ns': ep.origin_ns, 'clock_type': ep.clock,
                            'touches': len(found)})
        result = solve(sim, touches, args.side, surface_z=args.surface_z,
                       free_surface=args.free_surface)
        result['sources'] = sources
        result['offsets_file'] = {k: v for k, v in result['estimate'].items()
                                  if k != 'surface_z_m'}
        write_json(args.output, result)
        print(json.dumps({'touches': result['touches'], 'estimate_rad': result['estimate'],
                          'std_error_rad': result['std_error'],
                          'residual_rms_after_m': result['residual_rms_after_m']}, indent=2))
    elif command == 'fk':
        from .verification import verify_fk
        rng = np.random.default_rng(99)
        vectors = rng.uniform(-0.75, 0.75, (32, 12))
        write_json(args.output, [verify_fk(sim, path, vectors) for path in args.urdf])
    elif command == 'calibrate':
        if args.stride < 1:
            raise ValueError('Calibration stride must be positive')
        from .calibration import fit_hand_eye, fit_intrinsics, fixed_extrinsic, observe
        import cv2
        import yaml
        cv2.setNumThreads(1)
        ep, stats = read_mcap(args.episode)
        measured = json.loads(args.intrinsics.read_text()) if args.intrinsics else {}
        cameras = {}
        for video in sorted(args.episode.glob('videos/*/camera*.mp4')):
            if video.stem in cameras:
                raise ValueError('Select a calibration episode containing one video per camera')
            data = observe(video, video.with_name(f'{video.stem}_timestamps.parquet'),
                           config['board'], args.stride, args.arrow_python, ep)
            camera_info = args.episode / 'camera_info' / f'{video.stem}.yaml'
            if camera_info.is_file():
                info = yaml.safe_load(camera_info.read_text())
                data['recorded_camera_info'] = {key: info.get(key)
                                                for key in ('k', 'd', 'distortion_model')}
            data['intrinsics'] = fit_intrinsics(data, config['board'])
            if video.stem in measured:
                k, d = (np.asarray(measured[video.stem][field])
                        for field in ('intrinsics_px', 'distortion'))
                data['supplied_intrinsics'] = measured[video.stem]
                data['board_relative_extrinsics'] = fixed_extrinsic(data, config['board'], k, d)
            if video.stem in {'camera1', 'camera2'}:
                fit = data.get('supplied_intrinsics', data['intrinsics'])
                data['hand_eye'] = [fit_hand_eye(data, fit, config['board'], sim, side)
                                    for side in ('left', 'right')]
            cameras[video.stem] = data
        if not cameras:
            raise ValueError('No camera videos found under the recorded episode')
        write_json(args.output, {'recording': stats, 'cameras': cameras,
                                 'alignment': 'candidate recv_ns vs MCAP log timestamps'})
    else:
        from .replay import Replay, calibrated_episode, export, viewer
        if args.mcap:
            ep, stats = read_mcap(args.mcap)
            videos = {}
        else:
            ep, videos = read_lerobot(args.lerobot, args.episode, args.arrow_python)
            stats = {'episode': args.episode, 'dataset': args.lerobot.name}
        calibration = config.get('replay_calibration')
        if command == 'rl':
            from .learning import train
            # Train on the same calibrated joint coordinates that replay and ACT use.
            ep = calibrated_episode(ep, calibration) if calibration else ep
            path = args.mcap or args.lerobot
            source = {'name': path.name, 'parent': path.parent.name, 'episode': args.episode,
                      'clock_type': ep.clock, 'begin_s': ep.begin, 'end_s': ep.end,
                      'origin_ns': ep.origin_ns}
            train(sim, ep, args.output, iterations=args.iterations, candidates=args.candidates,
                  steps=args.steps, hz=args.hz, limit_rad=args.limit_rad, seed=args.seed,
                  video_output=args.video_output, source=source)
            return
        replay = Replay(sim, calibrated_episode(ep, calibration) if calibration else ep, args.mode)
        if command == 'viewer':
            import sys
            viewer(replay, args.speed, control_pipe=sys.stdin if args.studio_controls else None,
                   preview_directory=args.camera_preview)
            return
        comparison = None
        if args.compare:
            if args.video_file:
                raise ValueError('Video comparison requires an output folder')
            mapping = json.loads(args.compare.read_text())
            comparison = {camera: videos[key] for camera, key in mapping.items()}
        report = export(replay, args.video_file or args.output, args.camera or ['overview'],
                        args.fps, args.speed, args.width, args.height, args.clip_s, comparison,
                        single_file=args.video_file is not None)
        if args.video_file is not None:
            print(f'Saved MP4: {args.video_file}', flush=True)
            return
        report['source'] = stats
        report['scene'] = 'calibration' if args.calibration_scene else 'task'
        write_json(args.output / 'report.json', report)


if __name__ == '__main__':
    arguments = parser().parse_args()
    try:
        run(arguments)
    except (ValueError, ImportError, OSError, RuntimeError) as exc:
        raise SystemExit(f'OMX simulation: {exc}') from exc
