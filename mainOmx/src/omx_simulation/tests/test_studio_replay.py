"""Regression coverage for Studio replay source resolution."""
from tkinter import StringVar, Tcl

from omx_simulation.studio import BLOCK_LAYOUTS, PHYSICS_REPLAY, Studio
import pytest


@pytest.fixture
def studio(tmp_path):
    app = Studio.__new__(Studio)
    app.workspace = tmp_path
    interp = Tcl()
    app.replay_source = StringVar(interp, value='MCAP')
    app.replay_path = StringVar(interp, value='rosbag2/Task_5_right_T_MCAP')
    app.replay_episode = StringVar(interp, value='1')
    app.block_layout = StringVar(interp, value=next(iter(BLOCK_LAYOUTS)))
    app.layout_seed = 42
    app.replay_mode = StringVar(interp, value=PHYSICS_REPLAY)
    app.replay_speed = StringVar(interp, value='1.0')
    return app


def test_task_folder_passes_the_numbered_bag_with_all_segments(studio):
    episode = studio.path_for(studio.replay_path.get()) / '1'
    episode.mkdir(parents=True)
    (episode / 'metadata.yaml').touch()
    (episode / '1_0.mcap').touch()
    (episode / '1_1.mcap').touch()
    argv = studio.replay_arguments()
    assert argv[:2] == ['--mcap', str(episode)]
    assert argv[-2:] == ['--block-layout', '1']

    studio.replay_episode.set('2')
    with pytest.raises(ValueError, match='Task_5_right_T_MCAP/2'):
        studio.replay_arguments()


def test_direct_mcap_and_episode_folder_ignore_the_number_field(studio):
    episode = studio.path_for(studio.replay_path.get()) / '3'
    episode.mkdir(parents=True)
    recording = episode / '3_0.mcap'
    recording.touch()
    studio.replay_episode.set('invalid')

    for selection in (episode, recording):
        studio.replay_path.set(str(selection))
        assert studio.replay_arguments()[:2] == ['--mcap', str(recording)]


def test_lerobot_info_file_keeps_episode_selection(studio):
    dataset = studio.workspace / 'lerobot' / 'example'
    info = dataset / 'meta' / 'info.json'
    info.parent.mkdir(parents=True)
    info.touch()
    studio.replay_path.set(str(info))
    studio.replay_source.set('LeRobot')
    assert studio.replay_arguments()[:4] == ['--lerobot', str(dataset), '--episode', '1']


def test_studio_keeps_random_layout_for_viewer_and_export(studio, monkeypatch):
    monkeypatch.setattr('omx_simulation.studio.randbits', lambda _: 81)
    studio.block_layout.set('3 · 랜덤 (양팔)')
    studio.select_block_layout(None)
    expected = ['--block-layout', '3', '--layout-seed', '81']
    assert studio.block_arguments() == expected
    assert studio.block_arguments() == expected


def test_studio_passes_the_recorded_episode_layout(studio):
    studio.recorded_layout = StringVar(Tcl(), value=' Task_7:54 ')
    studio.block_layout.set('녹화 에피소드 배치')
    studio.select_block_layout(None)
    assert studio.block_arguments() == ['--recorded-layout', 'Task_7:54']
