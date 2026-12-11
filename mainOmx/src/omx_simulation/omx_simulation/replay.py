"""Timestamp-based replay, viewer controls, and offscreen MP4 export."""
from contextlib import contextmanager, ExitStack
from functools import lru_cache
import hashlib
import json
import math
import os
from pathlib import Path
import select
import subprocess
import time
import uuid

import cv2
import mujoco
import numpy as np

from .joints import CHANNELS
from .scene import CAMERA_PROP_GROUP


def joint_mapping(calibration):
    """Return functions mapping robot joint vectors to the simulation joints and back."""
    calibration = calibration or {}
    offsets = calibration.get('joint_offsets_rad', {})
    grippers = calibration.get('gripper_affine', {})
    if not set(offsets) <= set(CHANNELS):
        raise ValueError('Replay calibration contains an unknown joint')
    if not set(grippers) <= {c for c in CHANNELS if c.endswith('.gripper_joint_1')}:
        raise ValueError('Replay aperture calibration requires a named gripper joint')
    delta = np.asarray([offsets.get(c, 0.) for c in CHANNELS], dtype=float)
    if not np.isfinite(delta).all():
        raise ValueError('Replay joint offsets must be finite')
    affine = []
    for channel, parameters in grippers.items():
        scale, bias = parameters
        if not np.isfinite([scale, bias]).all() or scale <= 0:
            raise ValueError('Replay aperture calibration requires positive finite scale')
        affine.append((CHANNELS.index(channel), scale, bias))

    def to_sim(values):
        positions = np.asarray(values, dtype=float) + delta
        for index, scale, bias in affine:
            positions[..., index] = scale * positions[..., index] + bias
        return positions

    def to_robot(values):
        positions = np.array(values, dtype=float)
        for index, scale, bias in affine:
            positions[..., index] = (positions[..., index] - bias) / scale
        return positions - delta

    return to_sim, to_robot


def calibrated_episode(episode, calibration):
    """Translate one replay into the configured simulation joint coordinates."""
    from .recordings import Episode, Track

    to_sim, _ = joint_mapping(calibration)

    def convert(track):
        return Track(track.time, to_sim(track.values))

    return Episode(convert(episode.state), convert(episode.action), episode.begin, episode.end,
                   episode.clock, episode.origin_ns)


class Replay:
    """Sample measured poses or drive the shared model with recorded targets."""

    MODES = ('state', 'action_qpos', 'action')

    def __init__(self, sim, episode, mode):
        if mode not in self.MODES:
            raise ValueError(f'Replay mode must be one of {self.MODES}')
        self.sim, self.episode, self.mode = sim, episode, mode
        self.contact_pairs = set()
        self.max_normal_force = 0.0
        self.max_penetration = 0.0
        self.limited_steps = 0
        self.steps = 0
        self.reset()

    def reset(self):
        """Restart at the first pose of the selected mode and clear run metrics."""
        first = (self.episode.action.at(self.episode.begin, hold=True)
                 if self.mode == 'action_qpos' else self.episode.state.at(self.episode.begin))
        self.sim.reset(first)
        self.contact_pairs.clear()
        self.max_normal_force = 0.0
        self.max_penetration = 0.0
        self.limited_steps = 0
        self.steps = 0

    def sample(self, source_time):
        """Advance on physics ticks or apply the timestamp-aligned measured pose."""
        begin = self.episode.begin
        if self.mode != 'action':
            track = self.episode.state if self.mode == 'state' else self.episode.action
            self.sim.set_state(track.at(source_time, hold=self.mode == 'action_qpos'))
            self.sim.data.time = source_time - begin
            return
        if self.sim.data.time > source_time - begin + 1e-9:
            self.reset()
        step = self.sim.model.opt.timestep
        while self.sim.data.time + step <= source_time - begin + 1e-9:
            q = self.episode.action.at(begin + self.sim.data.time, hold=True)
            self.sim.set_action(q)
            self.limited_steps += int(np.any(self.sim.data.ctrl[self.sim.actuators] != q))
            self.sim.step()
            self.steps += 1
            force = np.zeros(6)
            for index, contact in enumerate(self.sim.data.contact[:self.sim.data.ncon]):
                self.contact_pairs.add(tuple(sorted((int(contact.geom1), int(contact.geom2)))))
                self.max_penetration = max(self.max_penetration, -float(contact.dist))
                mujoco.mj_contactForce(self.sim.model, self.sim.data, index, force)
                self.max_normal_force = max(self.max_normal_force, float(force[0]))
        mujoco.mj_forward(self.sim.model, self.sim.data)


@contextmanager
def video_writer(path, width, height, fps):
    """Encode an RGB frame stream and publish a complete MP4 atomically."""
    temp = path.with_name(f'.{path.stem}.{uuid.uuid4().hex}.mp4')
    cmd = ['ffmpeg', '-nostdin', '-v', 'error', '-n', '-threads', '1',
           '-f', 'rawvideo', '-pixel_format', 'rgb24', '-video_size', f'{width}x{height}',
           '-framerate', str(fps), '-i', '-', '-an', '-c:v', 'libx264',
           '-threads', '2', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(temp)]
    try:
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as process:
            yield process.stdin
            process.stdin.close()
            if process.wait():
                raise RuntimeError(f'ffmpeg failed for {path.name}')
        path.hardlink_to(temp)
        temp.unlink()
    finally:
        temp.unlink(missing_ok=True)


@lru_cache(maxsize=16)
def _distortion_map(width, height, sensor_width, sensor_height, intrinsics, distortion):
    """Map distorted pixels to a render wide enough to sample every output ray."""
    sx, sy = width / sensor_width, height / sensor_height
    resize = np.array([[sx, 0, (sx - 1) / 2], [0, sy, (sy - 1) / 2], [0, 0, 1]])
    k = resize @ np.asarray(intrinsics).reshape(3, 3)
    grid = np.stack(np.meshgrid(np.arange(width), np.arange(height)), axis=-1).astype(float)
    criteria = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 80, 1e-7)
    undistorted = cv2.undistortPointsIter(grid.reshape(-1, 1, 2), k,
                                          np.asarray(distortion), None, k, criteria)
    center = k[:2, 2]
    rays = undistorted.reshape(height, width, 2) - center
    available = np.where(rays < 0, center, [width - 1, height - 1] - center)
    scale = max(1.0, float(np.max(np.abs(rays) / available)))
    return scale, (center + rays / scale).astype(np.float32)


def _render_with_soft_mat_shadows(renderer, sim, settings):
    """Spread only the cast-shadow contribution on the visible mat."""
    shaded = renderer.render()
    lighting = sim.config.get('ceiling_lighting', {})
    sigma = lighting.get('mat_shadow_sigma_px', 0.0) * renderer.width / 640
    shadow_flag = mujoco.mjtRndFlag.mjRND_SHADOW
    if not sigma or not renderer.scene.flags[shadow_flag] or 'resolution' not in settings:
        return shaded
    if 'parent' in settings:
        sigma *= 1.4
    renderer.scene.flags[shadow_flag] = False
    try:
        lit = renderer.render()
        renderer.enable_segmentation_rendering()
        try:
            segments = renderer.render()
        finally:
            renderer.disable_segmentation_rendering()
    finally:
        renderer.scene.flags[shadow_flag] = True
    mat = ((segments[..., 0] == sim.model.geom('mat').id)
           & (segments[..., 1] == mujoco.mjtObj.mjOBJ_GEOM))
    weights = mat.astype(np.float32)
    transmission = np.minimum(1.0, shaded.sum(axis=2) / np.maximum(lit.sum(axis=2), 1))
    extent = (max(1, renderer.width // 2), max(1, renderer.height // 2))
    small = cv2.resize(weights, extent, interpolation=cv2.INTER_AREA)
    light = cv2.resize((transmission * weights).astype(np.float32), extent,
                       interpolation=cv2.INTER_AREA)
    smooth = (cv2.GaussianBlur(light, (0, 0), sigma / 2)
              / np.maximum(cv2.GaussianBlur(small, (0, 0), sigma / 2), 1e-6))
    smooth = cv2.resize(smooth, (renderer.width, renderer.height),
                        interpolation=cv2.INTER_LINEAR)
    shaded[mat] = np.rint(lit[mat] * np.clip(smooth[mat, None], 0, 1)).astype(np.uint8)
    return shaded


def render_camera(renderer, sim, camera, option=None):
    """Render a camera and apply its optional lens and image response."""
    settings = sim.config['cameras'].get(camera, {})
    appearance = settings.get('appearance')
    renderer.update_scene(sim.data, camera=camera, scene_option=option)
    sim.add_mat_shadows(renderer.scene)
    calibrated = 'intrinsics_px' in settings
    if calibrated:
        width, height = renderer.width, renderer.height
        cw, ch = settings['resolution']
        if width * ch != height * cw:
            raise ValueError('Calibrated camera output must preserve the sensor aspect ratio')
    if calibrated and 'distortion' in settings:
        scale, mapped = _distortion_map(width, height, cw, ch,
                                        tuple(np.ravel(settings['intrinsics_px'])),
                                        tuple(settings['distortion']))
        # Widen the temporary render frustum for rays beyond the pinhole image.
        for view in renderer.scene.camera:
            view.frustum_top *= scale
            view.frustum_bottom *= scale
            view.frustum_width *= scale
            view.frustum_center *= scale
        image = cv2.remap(_render_with_soft_mat_shadows(renderer, sim, settings),
                          mapped, None, cv2.INTER_LINEAR)
    else:
        image = _render_with_soft_mat_shadows(renderer, sim, settings)
    return apply_camera_appearance(image, appearance) if appearance is not None else image


@lru_cache(maxsize=16)
def _appearance_lut(exposure_ev, contrast, white_balance_rgb, black_level):
    """Apply camera gain and contrast in linear light around middle gray."""
    srgb = np.linspace(0, 1, 256)[:, None]
    linear = np.where(srgb <= 0.04045, srgb / 12.92, ((srgb + 0.055) / 1.055) ** 2.4)
    exposed = linear * 2.0 ** exposure_ev * np.asarray(white_balance_rgb)
    corrected = np.clip(0.18 * (exposed / 0.18) ** contrast, 0, 1)
    encoded = np.where(corrected <= 0.0031308, 12.92 * corrected,
                       1.055 * corrected ** (1 / 2.4) - 0.055)
    encoded = np.clip((encoded - black_level) / (1 - black_level), 0, 1)
    return np.rint(255 * encoded[:, None, :]).astype(np.uint8)


def apply_camera_appearance(image, appearance):
    """Apply the configured simulation image response to an RGB uint8 frame."""
    lut = _appearance_lut(appearance['exposure_ev'], appearance['contrast'],
                          tuple(appearance['white_balance_rgb']), appearance.get('black_level', 0))
    rgb = cv2.LUT(image, lut)
    hue = appearance.get('hue_offset_deg', 0)
    if hue:
        hsv = cv2.cvtColor(rgb.astype(np.float32) / 255, cv2.COLOR_RGB2HSV)
        hsv[:, :, 0] = (hsv[:, :, 0] + hue) % 360
        rgb = np.rint(255 * cv2.cvtColor(hsv, cv2.COLOR_HSV2RGB)).astype(np.uint8)
    return rgb


def reference_frame(cap, video, pts):
    """Resolve a LeRobot CFR clip timestamp without crossing episode boundaries."""
    rate = cap.get(cv2.CAP_PROP_FPS)
    if not math.isfinite(rate) or rate <= 0:
        raise ValueError('Cannot determine the recorded video frame rate')
    start = round(video['from_timestamp'] * rate)
    end = round(video['to_timestamp'] * rate)
    if end <= start:
        raise ValueError('Recorded video episode has no frames')
    return max(start, min(round(pts * rate), end - 1))


def appearance(reference, simulated):
    """Measure aligned image brightness, RGB mean differences, and luminance SSIM."""
    a = cv2.cvtColor(reference, cv2.COLOR_RGB2GRAY).astype(np.float64)
    b = cv2.cvtColor(simulated, cv2.COLOR_RGB2GRAY).astype(np.float64)
    mu, nu, a2, b2, cross = [cv2.GaussianBlur(frame, (11, 11), 1.5)
                             for frame in (a, b, a * a, b * b, a * b)]
    c1, c2 = (0.01 * 255)**2, (0.03 * 255)**2
    ssim = ((2 * mu * nu + c1) * (2 * (cross - mu * nu) + c2) /
            ((mu * mu + nu * nu + c1) * (a2 - mu * mu + b2 - nu * nu + c2)))
    return np.r_[(simulated.astype(float) - reference).mean(axis=(0, 1)),
                 np.mean(np.abs(a - b)), ssim.mean()]


def export(replay, destination, cameras, fps, speed, width, height, clip=None, real_videos=None,
           *, single_file=False):
    """Export individual cameras and optional aligned real/simulation comparison frames."""
    if (not np.isfinite([fps, speed]).all() or min(fps, speed) <= 0 or
            width <= 0 or height <= 0 or width % 2 or height % 2):
        raise ValueError('Positive FPS/speed and positive even dimensions are required')
    replay.reset()
    ep, sim = replay.episode, replay.sim
    duration = ep.end - ep.begin if clip is None else min(ep.end - ep.begin, clip)
    if not math.isfinite(duration) or duration <= 0:
        raise ValueError('Clip duration must be positive')
    cameras = tuple(dict.fromkeys(cameras))
    if not cameras or any(camera not in sim.config['cameras'] for camera in cameras):
        raise ValueError('Unknown or empty camera selection')
    frames = max(1, math.ceil(duration * fps / speed - 1e-9))
    dest = Path(destination)
    if single_file:
        if dest.suffix.lower() != '.mp4' or len(cameras) not in (1, 4) or real_videos:
            raise ValueError('A single MP4 requires one camera or four cameras without comparison')
        if dest.exists():
            raise FileExistsError(f'Video already exists: {dest.name}')
        camera_paths = {cameras[0]: dest} if len(cameras) == 1 else {}
        grid_path = dest if len(cameras) == 4 else None
    else:
        dest.mkdir(parents=True, exist_ok=False)
        camera_paths = {camera: dest / f'{camera}.mp4' for camera in cameras}
        grid_path = dest / 'grid.mp4' if len(cameras) == 4 else None
    sim.model.vis.global_.offwidth = width
    sim.model.vis.global_.offheight = height
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    state_error, target_error = [], []
    appearance_metrics = {}
    started = time.perf_counter()
    with ExitStack() as stack:
        renderer = stack.enter_context(mujoco.Renderer(sim.model, height=height, width=width))
        writers = {camera: stack.enter_context(video_writer(path, width, height, fps))
                   for camera, path in camera_paths.items()}
        compare = {}
        for name, video in (real_videos or {}).items():
            if name not in cameras:
                continue
            cap = cv2.VideoCapture(video['path'])
            stack.callback(cap.release)
            if not cap.isOpened():
                raise ValueError(f'Cannot open reference video {name}')
            stream = stack.enter_context(video_writer(dest / f'{name}_comparison.mp4',
                                                      2 * width, height, fps))
            compare[name] = cap, stream, video
            appearance_metrics[name] = []
        grid = (stack.enter_context(video_writer(grid_path, 2 * width, 2 * height, fps))
                if grid_path is not None else None)
        for i in range(frames):
            t = ep.begin + min(i * speed / fps, duration)
            replay.sample(t)
            state_error.append((sim.state() - ep.state.at(t))**2)
            target_error.append((sim.state() - ep.action.at(t, hold=True))**2)
            tiles = []
            for camera in cameras:
                image = render_camera(renderer, sim, camera, option)
                if camera in writers:
                    writers[camera].write(image.tobytes())
                if grid:
                    tiles.append(image.copy())
                if camera in compare:
                    cap, stream, video = compare[camera]
                    pts = video['from_timestamp'] + (t - ep.begin)
                    if pts >= video['to_timestamp'] + 1e-6:
                        raise ValueError(f'Reference video coverage ended before {camera} sample')
                    # LeRobot v3 stores the clip offset in the concatenated MP4.
                    cap.set(cv2.CAP_PROP_POS_FRAMES, reference_frame(cap, video, pts))
                    ok, reference = cap.read()
                    if not ok:
                        raise ValueError(f'Could not decode reference image for {camera}')
                    reference = cv2.cvtColor(reference, cv2.COLOR_BGR2RGB)
                    reference = cv2.resize(reference, (width, height))
                    stream.write(np.concatenate((reference, image), axis=1).tobytes())
                    appearance_metrics[camera].append(appearance(reference, image))
            if grid:
                grid.write(np.concatenate(
                               (np.concatenate(tiles[:2], axis=1),
                                np.concatenate(tiles[2:], axis=1)), axis=0).tobytes())
    files = {}
    for path in ([dest] if single_file else sorted(dest.glob('*.mp4'))):
        probe = subprocess.check_output(
            ['ffprobe', '-v', 'error', '-select_streams', 'v:0',
             '-show_entries', 'stream=duration,nb_frames,avg_frame_rate',
             '-of', 'json', str(path)], text=True)
        stream = json.loads(probe)['streams'][0]
        if (int(stream['nb_frames']) != frames
                or abs(float(stream['duration']) - duration / speed) > 1 / fps + 1e-6):
            raise RuntimeError(f'Unexpected presentation duration or frame count: {path.name}')
        files[path.name] = stream
    metrics = ('red_mean_delta', 'green_mean_delta', 'blue_mean_delta', 'luma_mae', 'luma_ssim')
    model_path = sim.description / 'mujoco/omx/omx.xml'
    return {'mode': replay.mode, 'clock': ep.clock, 'scene_config': sim.config,
            'robot_mjcf_sha256': hashlib.sha256(model_path.read_bytes()).hexdigest(),
            'mujoco_version': mujoco.__version__, 'source_duration_s': duration,
            'processing_wall_s': time.perf_counter() - started,
            'presentation_target_s': duration / speed,
            'fps': fps, 'speed': speed, 'files': files,
            'state_rmse_rad': np.sqrt(np.mean(state_error, axis=0)).tolist(),
            'target_rmse_rad': np.sqrt(np.mean(target_error, axis=0)).tolist(),
            'appearance': {key: dict(zip(metrics, np.mean(rows, axis=0).tolist()))
                           for key, rows in appearance_metrics.items()},
            'physics_steps': replay.steps, 'actuator_clipped_steps': replay.limited_steps,
            'contact_geom_pair_count': len(replay.contact_pairs),
            'max_normal_contact_n': replay.max_normal_force if replay.mode == 'action' else None,
            'max_penetration_m': replay.max_penetration if replay.mode == 'action' else None}


def viewer(replay, speed, *, control_pipe=None, preview_directory=None):
    """Show a local passive viewer with pause, seek, reset and speed control."""
    import mujoco.viewer
    from .camera_preview import CameraPreview

    if not math.isfinite(speed) or speed <= 0:
        raise ValueError('Viewer speed must be positive')
    controls = {'paused': control_pipe is not None, 'seek': 0.0, 'rate': speed, 'reset': False}
    pipe = control_pipe.fileno() if control_pipe is not None else None
    pending = b''

    def key(code):
        if code == 32:
            controls['paused'] = not controls['paused']
        elif code in (262, 263):
            controls['seek'] += 1 if code == 262 else -1
        elif code in (45, 61):
            controls['rate'] *= 2 if code == 61 else 0.5
        elif code == 82:
            controls['reset'] = True

    position = replay.episode.begin
    last = time.monotonic()
    with mujoco.viewer.launch_passive(
            replay.sim.model, replay.sim.data, key_callback=key) as gui, CameraPreview(
                replay.sim, preview_directory) as preview:
        gui.opt.geomgroup[3] = 0
        gui.opt.geomgroup[CAMERA_PROP_GROUP] = 1
        print('MuJoCo Viewer ready', flush=True)
        while gui.is_running():
            now = time.monotonic()
            with gui.lock():
                if pipe is not None and select.select([pipe], [], [], 0)[0]:
                    received = os.read(pipe, 1024)
                    if not received:
                        break
                    *commands, pending = (pending + received).split(b'\n')
                    for command in commands:
                        if command == b'play':
                            controls['paused'] = False
                            controls['reset'] = position >= replay.episode.end
                        elif command == b'pause':
                            controls['paused'] = True
                        elif command == b'reset':
                            controls['paused'] = controls['reset'] = True
                        elapsed = position - replay.episode.begin
                        print(f'Replay {command.decode()} at {elapsed:.3f}s', flush=True)
                if controls['reset']:
                    replay.reset()
                    position = replay.episode.begin
                    controls['reset'] = False
                delta = 0 if controls['paused'] else (now - last) * controls['rate']
                position = np.clip(position + delta + controls['seek'], replay.episode.begin,
                                   replay.episode.end)
                controls['seek'] = 0
                replay.sample(position)
                gui.user_scn.ngeom = 0
                replay.sim.add_mat_shadows(gui.user_scn)
            gui.sync()
            preview.capture(revision=position)
            last = now
            time.sleep(1 / 60)
