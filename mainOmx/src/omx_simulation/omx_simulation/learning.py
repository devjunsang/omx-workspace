"""Simulation-only episodic search for a replay-assisted insertion policy."""
import hashlib
import json
import math

import numpy as np

from .environment import AssemblyEnvironment, residual_action


def insertion(sim):
    """Score the pose of the peg in the socket frame using the CAD dimensions."""
    peg, socket = (sim.data.body(name) for name in ('male', 'female'))
    socket_axes = socket.xmat.reshape(3, 3)
    peg_axes = socket_axes.T @ peg.xmat.reshape(3, 3)
    tip = socket_axes.T @ (peg.xpos - socket.xpos) + .026 * peg_axes[:, 2]
    lateral = float(np.linalg.norm(tip[:2]))
    down = float(np.clip(-peg_axes[2, 2], -1., 1.))
    yaw = math.atan2(peg_axes[1, 0], peg_axes[0, 0])
    square_alignment = (1 + math.cos(4 * yaw)) / 2
    engaged = lateral < .004 and down > .98 and tip[2] < .027
    reward = -lateral / .10 - abs(tip[2] - .011) / .10
    reward += .35 * down + .15 * square_alignment
    reward += .5 * engaged
    inserted = (lateral < .001 and down > .995 and square_alignment > .99
                and .009 <= tip[2] <= .013)
    return float(reward), bool(inserted), False, {
        'peg_tip_in_socket_m': tip.tolist(), 'inserted_pose': bool(inserted),
    }


def train(sim, episode, output, *, iterations, candidates, steps, hz, limit_rad, seed,
          video_output=None, source=None):
    """Fit a time-indexed residual with the cross-entropy method on episodic return."""
    if (iterations < 1 or candidates < 4 or steps < 1 or not math.isfinite(hz) or hz <= 0
            or hz * sim.model.opt.timestep > 1 or not math.isfinite(limit_rad) or limit_rad <= 0):
        raise ValueError('Choose positive training settings and at least four candidates')
    if episode.begin + steps / hz > episode.end + 1e-9:
        raise ValueError('Training rollout exceeds the recorded episode duration')
    output.mkdir(parents=True, exist_ok=False)
    env = AssemblyEnvironment(sim, 1 / hz, evaluate=insertion)
    ranges = sim.model.actuator_ctrlrange[sim.actuators].T
    nominal = np.asarray([episode.action.at(episode.begin + step / hz, hold=True)
                          for step in range(steps)])
    phases = np.arange(steps) * min(8, steps) // steps
    shape = (min(8, steps), nominal.shape[1])
    rng = np.random.default_rng(seed)

    def rollout(offsets):
        env.reset(positions=episode.state.at(episode.begin))
        scores = []
        command_trace = []
        for index, action in enumerate(nominal):
            residual = offsets[phases[index]]
            command = np.clip(residual_action(action, residual, limit_rad), *ranges)
            _, reward, success, _, info = env.step(command)
            command_trace.append(command.tolist())
            scores.append(reward - .02 * float(np.mean(residual ** 2)))
            if success:
                break
        # Favor completing the task and reaching a useful pose even on unsuccessful runs.
        score = float(np.mean(scores) + scores[-1] + 5 * success)
        return score, info, command_trace

    center = np.zeros(shape)
    spread = np.full(shape, .45)
    best = center.copy()
    baseline, best_info, best_trace = rollout(best)
    best_score = baseline
    progress = []
    for iteration in range(iterations):
        samples = np.clip(rng.normal(center, spread, size=(candidates, *shape)), -1., 1.)
        samples[0] = best
        results = [rollout(sample) for sample in samples]
        elite = np.argsort([item[0] for item in results])[-max(2, candidates // 4):]
        center = samples[elite].mean(axis=0)
        spread = np.maximum(.05, samples[elite].std(axis=0))
        score, info, trace = results[elite[-1]]
        if score > best_score:
            best, best_score, best_info, best_trace = samples[elite[-1]], score, info, trace
        progress.append(best_score)
        print(f'Iteration {iteration + 1}/{iterations} | best return {best_score:.3f} '
              f'| insertion pose {best_info["inserted_pose"]}', flush=True)
    config_hash = hashlib.sha256(json.dumps(sim.config, sort_keys=True).encode()).hexdigest()
    report = {'mode': 'replay_residual_search', 'clock_type': 'simulation',
              'reference': source, 'scene_config_sha256': config_hash,
              'iterations': iterations, 'candidates': candidates,
              'policy_hz': hz, 'steps': steps, 'seed': seed, 'residual_limit_rad': limit_rad,
              'action_channels': env.action_channels, 'baseline_return': baseline,
              'best_return': best_score, 'best_pose': best_info, 'progress': progress,
              'residual_rad_by_phase': (best * limit_rad).tolist(),
              'actions_rad': best_trace}
    (output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    if video_output is not None:
        import mujoco
        from .replay import render_camera, video_writer

        option = mujoco.MjvOption()
        option.geomgroup[3] = 0
        env.reset(positions=episode.state.at(episode.begin))
        with mujoco.Renderer(sim.model, height=480, width=640) as renderer:
            with video_writer(video_output, 640, 480, hz) as sink:
                for command in best_trace:
                    env.step(command)
                    mujoco.mj_forward(sim.model, sim.data)
                    sink.write(render_camera(renderer, sim, 'overview', option).tobytes())
    return report
