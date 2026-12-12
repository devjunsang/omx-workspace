"""Compare twin motion profiles on separate tuning and evaluation seeds."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
from statistics import median
from unittest.mock import patch

import numpy as np

from omx_assembly.controller import Assembly, SOCKET_GRASP_PITCH
from omx_assembly.real_rig import write_json
from omx_assembly.skills import Skills
from omx_assembly.twin_layouts import shared_reach_layout
from omx_assembly.twin_motion import SIM_MOTION_PROFILES, motor_speed_limits
from omx_assembly.twin_rig import ARM_INDICES, TwinRig, simulated_socket_reference
from run_twin import assembled_truth

TUNING_SEEDS = (0, 21)
EVALUATION_SEEDS = (9, 22)

CANDIDATES = {'baseline': None, **SIM_MOTION_PROFILES}


def trial(seed, label, reference, *, grasp_override=None):
    config, _ = shared_reach_layout(seed)
    log = []
    try:
        with TwinRig(config, motion_profile=CANDIDATES[label]) as rig:
            rig.grasp_view_reference = reference
            step = rig.sim.step
            joints = np.array(rig.sim.joints)[ARM_INDICES]
            dofs = rig.sim.model.jnt_dofadr[joints]
            speeds, commands = [], []
            socket_samples = []
            watching_insertion = False
            count = 0

            def observe():
                nonlocal count
                step()
                count += 1
                if count % 5 == 0:
                    speeds.append(rig.sim.data.qvel[dofs].copy())
                    commands.append(rig.to_sim(rig.command)[ARM_INDICES])
                    if watching_insertion:
                        socket_samples.append(rig.part_pose('female'))

            rig.sim.step = observe
            insert = Skills.insert

            def observe_socket(arm, *args, **kwargs):
                nonlocal watching_insertion
                socket_samples.clear()
                socket_samples.append(rig.part_pose('female'))
                watching_insertion = True
                try:
                    return insert(arm, *args, **kwargs)
                finally:
                    watching_insertion = False

            with ExitStack() as overrides:
                overrides.enter_context(patch.object(Skills, 'insert', observe_socket))
                if grasp_override is not None:
                    overrides.enter_context(patch.object(Skills, 'grasp', grasp_override))
                left, right = Assembly(rig, config, log=log.append).run()
            truth = assembled_truth(rig)
            success = left.success and right.success and truth['leg_down'] and truth['inside']
            precise = bool(success and truth['tip_depth_mm'] >= 16.0
                           and truth['tip_offset_mm'] <= 0.5 and truth['head_turn_deg'] <= 3.0)
            dt = 5 * rig.sim.model.opt.timestep
            speeds, commands = np.asarray(speeds), np.asarray(commands)
            measured_acceleration = np.diff(speeds, axis=0) / dt
            command_speed = np.diff(commands, axis=0) / dt
            speed_caps = motor_speed_limits(rig.sim)[ARM_INDICES]
            socket_metrics = {}
            if socket_samples:
                initial_position, initial_rotation = socket_samples[0]
                shifts = [1000 * np.linalg.norm(position[:2] - initial_position[:2])
                          for position, _ in socket_samples]
                rotations = [(initial_rotation.inv() * rotation).magnitude()
                             for _, rotation in socket_samples]
                socket_metrics = {'socket_peak_shift_mm': float(max(shifts)),
                                  'socket_final_shift_mm': float(shifts[-1]),
                                  'socket_peak_rotation_deg': float(np.rad2deg(max(rotations)))}
            return {'seed': seed, 'success': bool(success), 'precise': precise, **socket_metrics,
                    'sim_time_s': rig.time(), **truth,
                    'command_peak_rad_s': float(np.abs(command_speed).max()),
                    'command_peak_fraction_of_cap': float(np.max(np.abs(command_speed) / speed_caps)),
                    'measured_peak_rad_s': float(np.abs(speeds).max()),
                    'measured_p95_acceleration_rad_s2': float(
                        np.percentile(np.max(np.abs(measured_acceleration), axis=1), 95)),
                    'dock_slowdowns': sum('settling error at the rim' in line for line in log),
                    'last_steps': log[-8:]}
    except (TypeError, ValueError, RuntimeError) as error:
        return {'seed': seed, 'success': False, 'precise': False,
                'error': str(error), 'last_steps': log[-8:]}


def summary(rows):
    return {'precise': sum(r['precise'] for r in rows), 'count': len(rows),
            'sim_time_median_s': median(r.get('sim_time_s', 10000) for r in rows),
            'socket_peak_shift_median_mm': median(r.get('socket_peak_shift_mm', 1000) for r in rows),
            'socket_peak_rotation_median_deg': median(
                r.get('socket_peak_rotation_deg', 1000) for r in rows),
            'measured_p95_acceleration_median_rad_s2': median(
                r.get('measured_p95_acceleration_rad_s2', 10000) for r in rows)}


def run_trials(seeds, label, reference):
    rows = []
    for seed in seeds:
        row = trial(seed, label, reference)
        rows.append(row)
        print(f'{label} seed {seed}: precise={row["precise"]} '
              f'time={row.get("sim_time_s")} mm_offset={row.get("tip_offset_mm")} '
              f'socket_peak_shift_mm={row.get("socket_peak_shift_mm")} '
              f'socket_peak_rotation_deg={row.get("socket_peak_rotation_deg")} '
              f'{row.get("error", "")}', flush=True)
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('camera_results', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--profiles', nargs='+', choices=CANDIDATES, default=list(CANDIDATES))
    parser.add_argument('--evaluation-seeds', nargs='+', type=int, default=EVALUATION_SEEDS)
    parser.add_argument('--baseline-results', type=Path)
    args = parser.parse_args()
    if set(TUNING_SEEDS) & set(args.evaluation_seeds):
        parser.error('tuning and evaluation seeds must be distinct')
    if 'baseline' not in args.profiles:
        parser.error('include baseline so the comparison has a control')
    args.output.mkdir(parents=True, exist_ok=False)
    reference = simulated_socket_reference(args.camera_results, SOCKET_GRASP_PITCH)
    baseline = {}
    if args.baseline_results:
        prior = json.loads(args.baseline_results.read_text())
        if Path(prior['camera_results']).resolve() != args.camera_results.resolve():
            parser.error('reused baseline must use the same camera calibration')
        for partition in ('tuning', 'evaluation'):
            baseline.update((r['seed'], r) for r in prior[partition]['baseline'])

    def benchmark(seeds, label):
        if label != 'baseline' or not baseline:
            return run_trials(seeds, label, reference)
        missing = [seed for seed in seeds if seed not in baseline]
        rows = {**baseline, **{r['seed']: r for r in run_trials(missing, label, reference)}}
        return [rows[seed] for seed in seeds]

    tuned = {}
    for label in args.profiles:
        tuned[label] = benchmark(TUNING_SEEDS, label)
        write_json(args.output / 'tuning.json', tuned)
        print(f'tuning {label}: {summary(tuned[label])}', flush=True)
    summaries = {label: summary(rows) for label, rows in tuned.items()}
    best = min(summaries, key=lambda label: (-summaries[label]['precise'],
                                            round(summaries[label]['socket_peak_shift_median_mm'], 2),
                                            round(summaries[label]['socket_peak_rotation_median_deg'], 2),
                                            summaries[label]['sim_time_median_s']))
    evaluation = {}
    for label in dict.fromkeys(('baseline', best)):
        evaluation[label] = benchmark(args.evaluation_seeds, label)
        write_json(args.output / 'evaluation.json', evaluation)
        print(f'held-out {label}: {summary(evaluation[label])}', flush=True)
    write_json(args.output / 'results.json', {
        'camera_results': str(args.camera_results), 'tuning_seeds': TUNING_SEEDS,
        'evaluation_seeds': args.evaluation_seeds, 'selected': best,
        'reused_baseline': str(args.baseline_results) if args.baseline_results else None,
        'tuning': tuned, 'evaluation': evaluation,
    })


if __name__ == '__main__':
    main()
