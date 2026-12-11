"""Initial part poses for the calibrated OMX MuJoCo scene."""
from random import Random

from .scene import PACKAGE, read_config

BASE_SCENE = PACKAGE / 'configs/scene_task5_dynamics.json'
LAYOUTS = ('1', '2', '3')


def layout_config(layout, seed=None):
    """Use the same scene calibration for all three simulated block layouts."""
    config = read_config(BASE_SCENE)
    if layout == '1':
        return config

    settings = read_config(PACKAGE / 'configs/block_layouts.json')
    parts = config['parts']
    parts['female'].update(settings['left_socket'])
    if layout == '3':
        rng = Random(seed)
        offsets = settings['random_xy_offsets_m']
        for name in ('male', 'female'):
            parts[name]['xy_m'] = [coordinate + rng.choice(offsets)
                                   for coordinate in parts[name]['xy_m']]
    return config


def recorded_layout_config(selection):
    """Use the start block poses measured in one recorded episode, e.g. 'Task_7:12'."""
    # Tasks match by prefix; the Task_7 alias concatenates Task_5 then Task_6 episodes.
    task, separator, number = str(selection).partition(':')
    if not separator or not number.strip().isdigit():
        raise ValueError('Recorded layout must look like Task_7:12')
    task, episode = task.strip(), int(number)
    settings = read_config(PACKAGE / 'configs/recorded_layouts.json')
    for alias, ranges in settings['aliases'].items():
        if alias.startswith(task) and task:
            for span in ranges:
                if span['first_episode'] <= episode < span['first_episode'] + span['count']:
                    task, episode = span['dataset'], episode - span['first_episode']
                    break
            else:
                raise ValueError(f'{alias} has no episode {number}')
            break
    matches = [name for name in settings['datasets'] if task and name.startswith(task)]
    if len(matches) != 1:
        raise ValueError(f'No single measured task matches {task!r}')
    dataset = settings['datasets'][matches[0]]
    if str(episode) in dataset['unavailable']:
        raise ValueError(f'{matches[0]} episode {episode}: {dataset["unavailable"][str(episode)]}')
    if str(episode) not in dataset['episodes']:
        raise ValueError(f'{matches[0]} has no measured episode {episode}')
    measured = dataset['episodes'][str(episode)]
    config = read_config(BASE_SCENE)
    for name in ('male', 'female'):
        config['parts'][name] = {key: measured[name][key] for key in
                                 ('xy_m', 'origin_height_above_mat_m', 'quat_wxyz')}
    return config
