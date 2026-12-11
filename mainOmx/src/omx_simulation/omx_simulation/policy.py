"""Local ACT checkpoint adapter using the saved LeRobot processors."""
import json
from pathlib import Path
import time

import cv2
import numpy as np


class ActPolicy:
    """Run ACT inference in-process with no connection to a robot runtime."""

    def __init__(self, checkpoint, device='cpu'):
        import torch
        from lerobot.configs.policies import PreTrainedConfig
        from lerobot.policies.act.modeling_act import ACTPolicy
        from lerobot.policies.factory import make_pre_post_processors

        path = Path(checkpoint)
        config = json.loads((path / 'config.json').read_text())
        if (config.get('type') != 'act'
                or config['input_features'].get('observation.state', {}).get('shape') != [12]
                or config['output_features'].get('action', {}).get('shape') != [12]):
            raise ValueError('Expected a local twelve-channel OMX ACT checkpoint')
        features = config['input_features']
        self.cameras = {key: tuple(value['shape']) for key, value in features.items()
                        if value['type'] == 'VISUAL'}
        if not all(shape[0] == 3 for shape in self.cameras.values()) or not self.cameras:
            raise ValueError('Expected RGB checkpoint cameras')
        if not all((path / file).is_file() for file in (
                'model.safetensors', 'policy_preprocessor.json', 'policy_postprocessor.json')):
            raise ValueError('Checkpoint weights or serialized processors missing')
        self.torch = torch
        policy_config = PreTrainedConfig.from_pretrained(str(path), local_files_only=True)
        policy_config.device = device
        policy_config.use_amp = False
        # The checkpoint already contains the backbone parameters.
        policy_config.pretrained_backbone_weights = None
        self.model = ACTPolicy.from_pretrained(
            str(path), config=policy_config, local_files_only=True, strict=True).to(device).eval()
        self.pre, self.post = make_pre_post_processors(
            self.model.config, pretrained_path=str(path),
            preprocessor_overrides={'device_processor': {'device': device}})
        self.reset()

    def reset(self):
        """Clear ACT's action queue before starting an episode."""
        self.model.reset()
        self.pre.reset()
        self.post.reset()

    def action(self, state, images):
        """Take raw RGB uint8 and absolute joint radians, return action radians."""
        if set(images) != set(self.cameras):
            raise ValueError('Input camera keys do not match the checkpoint')
        state = np.asarray(state, np.float32)
        if state.shape != (12,) or not np.isfinite(state).all():
            raise ValueError('Expected twelve finite state channels')
        item = {'observation.state': self.torch.from_numpy(state)}
        for key, (channels, height, width) in self.cameras.items():
            rgb = images[key]
            if rgb.shape != (height, width, channels) or rgb.dtype != np.uint8:
                raise ValueError(f'Unexpected frame shape or type for {key}')
            item[key] = self.torch.from_numpy(rgb.copy()).permute(2, 0, 1).float() / 255
        with self.torch.inference_mode():
            action = self.post(self.model.select_action(self.pre(item)))
        array = action.detach().cpu().numpy().reshape(-1)
        if array.shape != (12,) or not np.isfinite(array).all():
            raise ValueError('Invalid ACT action')
        return array


def offline(policy, episode_t, states, reference_actions, videos, frames):
    """Evaluate recorded images and positions, returning an action error report."""
    if not 0 < frames <= len(states):
        raise ValueError('Frame count must be inside the episode')
    captures = {key: cv2.VideoCapture(videos[key]['path']) for key in policy.cameras}
    predictions, latency = [], []
    try:
        for index in range(frames):
            images = {}
            for key, cap in captures.items():
                video = videos[key]
                pts = video['from_timestamp'] + float(episode_t[index])
                frame = round(pts * cap.get(cv2.CAP_PROP_FPS))
                inside = video['from_timestamp'] <= pts < video['to_timestamp']
                if not cap.isOpened() or not inside:
                    raise ValueError(f'Video timestamp outside episode for {key}')
                if int(cap.get(cv2.CAP_PROP_POS_FRAMES)) != frame:
                    cap.set(cv2.CAP_PROP_POS_FRAMES, frame)
                ok, image = cap.read()
                if not ok:
                    raise ValueError(f'Failed to decode {key} at time {pts}')
                images[key] = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            started = time.perf_counter()
            predictions.append(policy.action(states[index], images))
            latency.append(1000 * (time.perf_counter() - started))
    finally:
        for cap in captures.values():
            cap.release()
    return {'mode': 'offline_act', 'frames': frames, 'latency_ms': latency,
            'action_rmse_rad': np.sqrt(np.mean(
                (np.asarray(predictions) - reference_actions[:frames])**2, axis=0)).tolist(),
            'actions_rad': np.asarray(predictions).tolist()}


def closed_loop(policy, sim, cameras, hz, steps, video_output=None, *, live=False,
                stop_requested=None, preview_directory=None):
    """Feed rendered observations into ACT and step the local MuJoCo model."""
    import mujoco
    from .camera_preview import CameraPreview
    from .replay import joint_mapping, render_camera, video_writer

    # The policy sees and commands robot (encoder) joints; the replay calibration maps them.
    to_sim, to_robot = joint_mapping(sim.config.get('replay_calibration'))

    if set(cameras) != set(policy.cameras):
        raise ValueError('Each checkpoint key needs a simulation camera mapping')
    if any(name not in sim.config['cameras'] for name in cameras.values()):
        raise ValueError('Unknown simulation camera in ACT mapping')
    if not np.isfinite(hz) or hz <= 0 or hz * sim.model.opt.timestep > 1 or steps < 1:
        raise ValueError('Policy rate and step count must be compatible with the physics timestep')
    from contextlib import ExitStack
    actions, states, latency, timestamps = [], [], [], []
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    initial_time = sim.data.time
    with ExitStack() as stack:
        gui = None
        if live:
            from copy import copy
            from mujoco import viewer as native_viewer
            view_model = copy(sim.model)
            view_data = mujoco.MjData(view_model)
            mujoco.mj_copyData(view_data, view_model, sim.data)
            gui = stack.enter_context(native_viewer.launch_passive(
                view_model, view_data, show_right_ui=False))
            with gui.lock():
                gui.opt.geomgroup[3] = 0
                gui.cam.lookat[:] = [0, 0, .09]
                gui.cam.distance = .98
                gui.cam.azimuth = 52
                gui.cam.elevation = -30
            gui.sync()
            print('MuJoCo inference Viewer ready', flush=True)

        def stopped():
            return ((gui is not None and not gui.is_running())
                    or (stop_requested is not None and stop_requested()))

        preview = stack.enter_context(CameraPreview(sim, preview_directory))
        resolution = {(height, width) for _, height, width in policy.cameras.values()}
        renderers = {(h, w): stack.enter_context(mujoco.Renderer(sim.model, height=h, width=w))
                     for h, w in resolution}
        writer = overview = None
        if video_output is not None:
            if video_output.exists():
                raise ValueError('ACT video output already exists')
            overview = renderers.get((480, 640))
            if overview is None:
                overview = stack.enter_context(mujoco.Renderer(sim.model, height=480, width=640))
        for i in range(steps):
            if stopped():
                break
            cycle_start = time.monotonic()
            mujoco.mj_forward(sim.model, sim.data)
            images = {key: render_camera(renderers[h, w], sim, cameras[key], option).copy()
                      for key, (_, h, w) in policy.cameras.items()}
            if preview_directory is not None:
                preview.capture({cameras[key]: image for key, image in images.items()})
            state = to_robot(sim.state()).tolist()
            started = time.perf_counter()
            action = policy.action(state, images)
            if stopped():
                break
            latency.append(1000 * (time.perf_counter() - started))
            states.append(state)
            timestamps.append(float(sim.data.time) - initial_time)
            actions.append(action.tolist())
            if video_output is not None:
                if writer is None:
                    writer = stack.enter_context(video_writer(video_output, 640, 480, hz))
                writer.write(render_camera(overview, sim, 'overview', option).tobytes())
            sim.set_action(to_sim(action))
            until = initial_time + (i + 1) / hz
            while sim.data.time + sim.model.opt.timestep <= until + 1e-9:
                sim.step()
            if gui is not None and gui.is_running():
                mujoco.mj_forward(sim.model, sim.data)
                with gui.lock():
                    mujoco.mj_copyData(view_data, view_model, sim.data)
                    gui.user_scn.ngeom = 0
                    sim.add_mat_shadows(gui.user_scn)
                gui.sync()
                if i == 0 or (i + 1) % max(1, round(hz)) == 0:
                    print(f'Inference {i + 1}/{steps} | simulation {sim.data.time:.2f} s',
                          flush=True)
                time.sleep(max(0., 1 / hz - (time.monotonic() - cycle_start)))
        if live:
            print(f'Inference finished after {len(actions)} steps', flush=True)
    return {'mode': 'closed_loop_act', 'policy_hz': hz, 'timestamps_s': timestamps,
            'actions_rad': actions, 'states_rad': states, 'latency_ms': latency,
            'final_state_rad': to_robot(sim.state()).tolist(),
            'joint_frame': 'robot encoder (replay_calibration applied in simulation)'}
