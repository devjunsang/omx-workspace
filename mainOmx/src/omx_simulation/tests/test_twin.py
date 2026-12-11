"""Regression tests for scene, geometry, clocks, and file integrity."""
import mujoco
import numpy as np
from omx_simulation.calibration import board_points
from omx_simulation.joints import CHANNELS
from omx_simulation.recordings import Episode, Track
from omx_simulation.replay import calibrated_episode, Replay
from omx_simulation.scene import DESCRIPTION, PACKAGE, read_config, Simulation
from omx_simulation.verification import verify_fk
import pytest


def test_recorded_kinematic_channels_and_mimic():
    sim = Simulation()
    q = np.array([0.21, -1.32, 1.1, 0.42, -0.22, -0.09] * 2)
    sim.set_state(q)
    assert sim.state() == pytest.approx(q)
    assert sim.data.qpos[sim.mimic] == pytest.approx(-q[[5, 11]])
    report = verify_fk(sim, DESCRIPTION / 'urdf/omx_f/omx_f.urdf', [q, -q])
    for position_m, angle_rad in report['max_link_errors_m_rad'].values():
        assert position_m < 1e-9
        assert angle_rad < 1e-9


def test_finger_pad_material_applies_only_to_pad_segments():
    config = read_config(PACKAGE / 'configs/scene_task5_dynamics.json')
    pad = config['finger_pad']
    model = Simulation(config=config).model
    for side in ('left', 'right'):
        for link in (6, 7):
            for index in range(4):
                geom = model.geom(f'{side}/finger_{link}_segment_{index}')
                if index in pad['segments']:
                    assert geom.friction == pytest.approx(pad['friction'])
                    assert geom.condim == pad['condim'] and geom.priority == 1
                else:
                    assert geom.priority == 0 and geom.condim == 3


def test_finger_pad_material_rejects_invalid_values():
    config = read_config(PACKAGE / 'configs/scene_task5_dynamics.json')
    pad = config['finger_pad']
    for bad in ({**pad, 'segments': [4]}, {**pad, 'friction': [0, 0.005, 0.0001]},
                {**pad, 'condim': 5}, {**pad, 'unknown': 1}):
        with pytest.raises(ValueError, match='[Ff]inger pad'):
            Simulation(config={**config, 'finger_pad': bad})
    with pytest.raises(ValueError, match='CAD segment'):
        Simulation(config={**config, 'finger_contact_model': 'single_hull'})


def test_part_collision_adds_cad_chamfers_and_stiffness():
    config = {k: v for k, v in read_config().items() if k != 'part_collision'}
    settings = {'chamfers': True, 'friction': [0.25, 0.008, 0.0005],
                'solref': [0.004, 1], 'solimp': [0.95, 0.99, 0.001, 0.5, 2]}
    model = Simulation(config={**config, 'part_collision': settings}).model
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    names = ['male_peg_tip'] + [f'socket_{axis}_{side}_lead_in' for axis in 'xy'
                                for side in ('positive', 'negative')]
    for name in names + ['male_peg', 'socket_x_positive', 'female_floor']:
        geom = model.geom(name)
        assert geom.contype and geom.friction == pytest.approx(settings['friction'])
        assert geom.solref == pytest.approx(settings['solref'])
        assert geom.solimp == pytest.approx(settings['solimp'])
        assert geom.solmix == pytest.approx(1000)  # PLA stiffness wins against the mat

    def extent_mm(name, part):
        geom = model.geom(name)
        mesh = geom.dataid[0]
        start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
        local = model.mesh_vert[start:start + count] @ data.geom(name).xmat.reshape(3, 3).T
        points = (local + data.geom(name).xpos - data.body(part).xpos) @ \
            data.body(part).xmat.reshape(3, 3)
        return points.min(axis=0) * 1000, points.max(axis=0) * 1000

    low, high = extent_mm('male_peg_tip', 'male')
    np.testing.assert_allclose([low[0], high[0], low[2], high[2]], [-7, 7, 24.5, 26], atol=1e-6)
    low, high = extent_mm('socket_y_positive_lead_in', 'female')
    np.testing.assert_allclose([low[0], high[0], low[1], low[2], high[2]],
                               [-8.551, 8.551, 7.25, 25.4, 27], atol=1e-6)
    # Without the setting, the original box-only parts and default contacts remain.
    plain = Simulation(config=config).model
    assert plain.geom('male_peg').solref == pytest.approx([0.02, 1])
    with pytest.raises(KeyError):
        plain.geom('male_peg_tip')


@pytest.mark.parametrize('change', [
    {'chamfers': 1}, {'solref': [0, 1]}, {'solref': [0.004]},
    {'solimp': [0.99, 0.95, 0.001, 0.5, 2]},
    {'friction': [0, 0.008, 0.0005]}, {'friction': [float('nan'), 0, 0]}, {'unknown': 1}])
def test_part_collision_rejects_invalid_values(change):
    config = {k: v for k, v in read_config().items() if k != 'part_collision'}
    with pytest.raises(ValueError, match='Part collision'):
        Simulation(config={**config, 'part_collision': {'chamfers': True, **change}})


def test_finger_pad_stiffness_overrides_only_pad_segments():
    config = read_config(PACKAGE / 'configs/scene_task5_dynamics.json')
    pad = {**config['finger_pad'], 'solref': [0.01, 1]}
    model = Simulation(config={**config, 'finger_pad': pad}).model
    assert model.geom('right/finger_6_segment_3').solref == pytest.approx([0.01, 1])
    assert model.geom('right/finger_6_segment_0').solref == pytest.approx([0.02, 1])
    assert model.geom('right/finger_6_segment_3').solmix == pytest.approx(1)
    with pytest.raises(ValueError, match='solref'):
        Simulation(config={**config, 'finger_pad': {**pad, 'solref': [-1, 1]}})


def test_contact_noslip_iterations_rejects_invalid_values():
    config = read_config(PACKAGE / 'configs/scene_task5_dynamics.json')
    for value in (-1, 2.5, True, '10'):
        with pytest.raises(ValueError, match='no-slip'):
            Simulation(config={**config, 'contact_noslip_iterations': value})


def test_task5_contact_scene_preserves_finger_mass_and_kinematics():
    # Baseline: the original MJCF finger contacts and solver settings.
    original = {k: v for k, v in read_config().items() if k not in (
        'finger_contact_model', 'contact_impratio', 'contact_noslip_iterations', 'finger_pad')}
    baseline = Simulation(config=original)
    config = read_config(PACKAGE / 'configs/scene_task5_dynamics.json')
    sim = Simulation(config=config)
    assert sim.model.opt.impratio == 10
    assert baseline.model.opt.impratio == 1
    assert sim.model.opt.noslip_iterations == 10
    assert baseline.model.opt.noslip_iterations == 0
    for side in ('left', 'right'):
        tcp = f'{side}/end_effector_link'
        assert sim.data.body(tcp).xpos == pytest.approx(baseline.data.body(tcp).xpos)
        for link in (6, 7):
            name = f'{side}/link{link}'
            body = sim.model.body(name)
            previous = baseline.model.body(name)
            assert body.mass == pytest.approx(previous.mass)
            assert body.inertia == pytest.approx(previous.inertia)
            geoms = (sim.model.geom_bodyid == body.id) & (sim.model.geom_group == 3)
            assert np.count_nonzero(geoms) == 5
            assert np.count_nonzero(sim.model.geom_contype[geoms]) == 4


def _without_servo():
    config = read_config()
    config.pop('motor_servo')
    return config


def test_dynamixel_data_sheet_limits_and_time_profile():
    # The data-sheet profile itself, without the identified servo gains.
    sim = Simulation(config=_without_servo())
    actuators = sim.actuators
    np.testing.assert_allclose(sim.model.actuator_forcerange[actuators, 1],
                               [1.5, 1.5, 1.5, .52, .52, .2124] * 2)
    initial = sim.state()
    goal = initial.copy()
    goal[0] += .2
    for tick in range(25):
        sim.set_action(goal)
        sim.step()
        if tick == 0:
            assert sim.data.ctrl[actuators[0]] == pytest.approx(initial[0] + .00064)
    assert sim.data.ctrl[actuators[0]] == pytest.approx(goal[0])
    sim.data.qvel[sim.motors.dofs[0]] = np.deg2rad(61 * 6) / 2
    sim.data.qvel[sim.motors.dofs[6]] = -np.deg2rad(61 * 6) / 2
    sim.motors.prepare_step(sim.data)
    assert sim.model.actuator_forcerange[actuators[0]] == pytest.approx([-1.5, .75])
    assert sim.model.actuator_forcerange[actuators[6]] == pytest.approx([-.75, 1.5])
    sim.reset(initial)
    sim.step()
    np.testing.assert_allclose(sim.data.ctrl[actuators], initial)


def test_motor_servo_settings_replace_gains_and_friction():
    config = read_config(PACKAGE / 'configs/scene_task5_dynamics.json')
    servo = config['motor_servo']
    sim = Simulation(config=config)
    m, actuators = sim.model, sim.actuators
    kp = np.tile(servo['kp_nm_per_rad'], 2)
    kd = np.tile(servo['kd_nm_s_per_rad'], 2)
    np.testing.assert_allclose(m.actuator_gainprm[actuators, 0], kp)
    np.testing.assert_allclose(m.actuator_biasprm[actuators, 1], -kp)
    np.testing.assert_allclose(m.actuator_biasprm[actuators, 2], -kd)
    friction = m.dof_frictionloss[sim.motors.dofs]
    np.testing.assert_allclose(friction[:5], servo['frictionloss_nm'][:5])
    plain = Simulation(config=_without_servo())
    assert friction[5] == plain.model.dof_frictionloss[sim.motors.dofs[5]]
    initial = sim.state()
    goal = initial.copy()
    goal[0] += .2
    sim.set_action(goal)
    sim.motors.prepare_step(sim.data)
    position, velocity = sim.motors._reference(sim.data.time + m.opt.timestep)
    assert sim.data.ctrl[actuators[0]] == pytest.approx(
        position[0] + kd[0] / kp[0] * velocity[0])
    assert np.all(plain.model.actuator_gainprm[actuators, 0] == 50)


@pytest.mark.parametrize('change', [
    {'kp_nm_per_rad': [1.0] * 5},
    {'kp_nm_per_rad': [0.0] * 6},
    {'kd_nm_s_per_rad': [-1.0] * 6},
    {'frictionloss_nm': [float('nan')] * 6},
    {'derivative_on_error': 1},
    {'unknown': 1},
])
def test_motor_servo_rejects_invalid_values(change):
    config = read_config(PACKAGE / 'configs/scene_task5_dynamics.json')
    config['motor_servo'] = {**config['motor_servo'], **change}
    with pytest.raises(ValueError, match='Motor servo'):
        Simulation(config=config)
    config = read_config(PACKAGE / 'configs/scene_task5_dynamics.json')
    config['motor_model'] = 'legacy'
    with pytest.raises(ValueError, match='Motor servo'):
        Simulation(config=config)


def test_default_scene_and_act_use_the_replay_calibration():
    from omx_simulation.replay import joint_mapping
    default = read_config()
    task5 = read_config(PACKAGE / 'configs/scene_task5_dynamics.json')
    # Every scene shares the measured twin; only the block layout differs.
    assert {k for k in set(default) | set(task5) if default.get(k) != task5.get(k)} == {'parts'}
    assert default['cameras']['wrist_right'] == {
        **default['cameras']['wrist_right'],
        **{k: task5['cameras']['wrist_right'][k] for k in ('pos', 'optical_rotation')}}
    to_sim, to_robot = joint_mapping(default['replay_calibration'])
    q = np.linspace(-0.5, 0.5, len(CHANNELS))
    np.testing.assert_allclose(to_robot(to_sim(q)), q, atol=1e-12)
    arm = CHANNELS.index('right.joint4')
    gripper = CHANNELS.index('right.gripper_joint_1')
    offsets = default['replay_calibration']['joint_offsets_rad']
    scale, bias = default['replay_calibration']['gripper_affine']['right.gripper_joint_1']
    assert to_sim(q)[arm] == pytest.approx(q[arm] + offsets['right.joint4'])
    assert to_sim(q)[gripper] == pytest.approx(scale * q[gripper] + bias)
    to_sim, to_robot = joint_mapping(None)
    np.testing.assert_array_equal(to_sim(q), q)


def test_calibrated_block_layouts_only_change_part_poses():
    from omx_simulation.block_layouts import layout_config
    right = layout_config('1')
    left = layout_config('2')
    assert right == read_config(PACKAGE / 'configs/scene_task5_dynamics.json')
    assert right['parts']['male'] == left['parts']['male']
    assert right['parts']['female']['xy_m'] != left['parts']['female']['xy_m']
    assert right['parts']['female']['origin_height_above_mat_m'] == (
        left['parts']['female']['origin_height_above_mat_m'])
    random = layout_config('3', seed=42)
    assert random == layout_config('3', seed=42)
    assert random != layout_config('3', seed=43)
    for name, part in random['parts'].items():
        base = left['parts'][name]
        assert part == {**base, 'xy_m': part['xy_m']}
        for actual, center in zip(part['xy_m'], base['xy_m']):
            assert actual - center == pytest.approx(
                min((-0.008, 0.0, 0.008), key=lambda shift: abs(actual - center - shift)))
    assert {k for k in right if right[k] != left[k]} == {'parts'}
    assert {k for k in left if left[k] != random[k]} <= {'parts'}


def test_studio_replays_with_physics_by_default():
    from omx_simulation.replay import Replay
    from omx_simulation.studio import PHYSICS_REPLAY, REPLAY_MODES
    assert REPLAY_MODES[PHYSICS_REPLAY] == 'action'
    assert next(iter(REPLAY_MODES)) == PHYSICS_REPLAY
    assert sorted(REPLAY_MODES.values()) == sorted(Replay.MODES)


def test_replay_calibration_preserves_recordings_and_clock():
    state = Track(np.array([2., 3.]), np.zeros((2, len(CHANNELS))))
    action = Track(np.array([2., 2.5, 3.]), np.ones((3, len(CHANNELS))))
    episode = Episode(state, action, 2., 3., 'mcap_log_time', 42)
    result = calibrated_episode(episode, {
        'joint_offsets_rad': {'right.joint2': 0.1},
        'gripper_affine': {'right.gripper_joint_1': [0.8, 0.2]},
    })
    arm = CHANNELS.index('right.joint2')
    gripper = CHANNELS.index('right.gripper_joint_1')
    np.testing.assert_allclose(result.state.values[:, [arm, gripper]], [[0.1, 0.2]] * 2)
    np.testing.assert_allclose(result.action.values[:, [arm, gripper]], [[1.1, 1.0]] * 3)
    assert np.all(state.values == 0)
    assert np.all(action.values == 1)
    assert np.array_equal(result.action.time, action.time)
    assert (result.begin, result.end, result.clock, result.origin_ns) == (
        2., 3., 'mcap_log_time', 42)


def test_calibration_board_exclusion():
    task = Simulation()
    calib = Simulation(calibration=True)
    assert mujoco.mj_name2id(task.model, mujoco.mjtObj.mjOBJ_BODY, 'calibration_target') == -1
    board = calib.model.body('calibration_target')
    geoms = np.flatnonzero(calib.model.geom_bodyid == board.id)
    assert len(geoms) == 28
    assert not calib.model.geom_contype[geoms].any()
    assert not calib.model.geom_conaffinity[geoms].any()
    assert board_points([9, 6], 0.03).shape == (40, 3)


def test_table_mat_and_base_placement():
    sim = Simulation()
    table = sim.model.geom('table')
    mat = sim.model.geom('mat')
    assert 2 * table.size[:2] == pytest.approx([0.680, 0.480])
    assert mat.pos[0] - mat.size[0] == pytest.approx(-0.300)
    assert mat.pos[0] + mat.size[0] == pytest.approx(0.318)
    extents = []
    expected = (('left', [-0.205971327, -0.179262394], -0.010924777, -0.00000924),
                ('right', [0.205971327, -0.180737607], -0.017092226, 0.00187397))
    for side, center_xy, relative_yaw, overhang_m in expected:
        body = sim.model.body(f'{side}/link0')
        geom = sim.model.body_geomadr[body.id]
        mesh = sim.model.geom_dataid[geom]
        start = sim.model.mesh_vertadr[mesh]
        stop = start + sim.model.mesh_vertnum[mesh]
        rotation = sim.data.geom_xmat[geom].reshape(3, 3)
        vertices = sim.model.mesh_vert[start:stop] @ rotation.T + sim.data.geom_xpos[geom]
        bottom = vertices[np.isclose(vertices[:, 2], vertices[:, 2].min(), atol=1e-7)]
        center = (bottom.min(axis=0) + bottom.max(axis=0)) / 2
        assert center == pytest.approx([*center_xy, mat.pos[2] + mat.size[2]])
        yaw = np.arctan2(sim.data.xmat[body.id, 3], sim.data.xmat[body.id, 0])
        assert yaw == pytest.approx(np.pi / 2 + relative_yaw)
        assert -table.size[1] - vertices[:, 1].min() == pytest.approx(overhang_m, abs=1e-7)
        extents.append((vertices[:, 0].min(), vertices[:, 0].max()))
    assert extents[0][0] + table.size[0] == pytest.approx(0.058465, abs=1e-6)
    assert extents[1][0] - extents[0][1] == pytest.approx(0.260501, abs=1e-6)
    assert table.size[0] - extents[1][1] == pytest.approx(0.058151, abs=1e-6)


def test_base_height_offsets_are_independent():
    config = read_config()
    config['base_left']['mat_z_offset_m'] = 0.005
    sim = Simulation(config=config)
    assert sim.data.body('left/link0').xpos == pytest.approx(
        [*config['base_left']['center_xy_m'], 0.009])
    assert sim.data.body('right/link0').xpos == pytest.approx(
        [*config['base_right']['center_xy_m'], 0.004])


def test_classroom_background_preserves_camera_and_dynamics():
    config = read_config()
    config.pop('classroom')
    bare = Simulation(config=config)
    room = Simulation()
    decor = room.model.body('classroom')
    geoms = room.model.geom_bodyid == decor.id
    assert np.any(geoms)
    assert not room.model.geom_contype[geoms].any()
    assert not room.model.geom_conaffinity[geoms].any()
    assert room.model.texture('classroom_background').type[0] == mujoco.mjtTexture.mjTEXTURE_SKYBOX
    assert all('wall' not in room.model.geom(i).name for i in np.flatnonzero(geoms))
    floor = room.model.geom('classroom_floor')
    floor_z = (floor.pos + floor.size)[2]
    assert floor_z == pytest.approx(-0.68)
    for name, length in (('workbench', 0.66), ('adjacent_desk', 0.652)):
        leg = room.model.geom(f'classroom_{name}_leg_0')
        assert leg.pos[2] - leg.size[2] == pytest.approx(floor_z)
        assert 2 * leg.size[2] == pytest.approx(length)
    np.testing.assert_array_equal(room.data.cam_xpos, bare.data.cam_xpos)
    np.testing.assert_array_equal(room.data.cam_xmat, bare.data.cam_xmat)
    for sim in (room, bare):
        target = sim.state() + 0.025
        sim.set_action(target)
        for _ in range(20):
            sim.step()
    np.testing.assert_array_equal(room.data.qpos, bare.data.qpos)


def test_square_socket_preserves_clearance_at_insertion_depth():
    sim = Simulation()
    male = sim.model.joint('male').qposadr[0]
    female = sim.model.joint('female').qposadr[0]
    x, y, z = sim.data.qpos[female:female + 3]
    upside_down = np.zeros(4)
    mujoco.mju_mulQuat(upside_down, sim.data.qpos[female + 3:female + 7],
                       np.array([0., 1., 0., 0.]))
    sim.data.qpos[male:male + 7] = [x, y, z + 0.036_001, *upside_down]
    parts = {sim.model.body(name).id for name in ('male', 'female')}

    def touching():
        mujoco.mj_forward(sim.model, sim.data)
        return any(set(sim.model.geom_bodyid[list(c.geom)]) == parts
                   for c in sim.data.contact[:sim.data.ncon])

    assert not touching()
    sim.data.qpos[male] += 0.001
    assert touching()


def test_only_socket_bevel_uses_dark_finish():
    model = Simulation().model
    socket = model.geom('female_visual')
    bevel = model.geom('socket_bevel_visual')
    white = model.material('pla_white').id
    marker = model.material('pla_marker').id
    assert model.geom('male_visual').matid[0] == socket.matid[0] == white
    assert bevel.matid[0] == marker
    materials = [white, marker]
    for values in (model.mat_specular, model.mat_shininess, model.mat_reflectance):
        assert not values[materials].any()
    assert np.all(model.mat_texid[materials] == -1)
    assert model.mat_rgba[marker, :3].max() < 0.10
    assert not any('_edge_' in model.geom(i).name for i in range(model.ngeom))
    assert model.mesh_facenum[socket.dataid[0]] == 44
    assert model.mesh_facenum[bevel.dataid[0]] == 8
    for geom in (socket, bevel):
        assert geom.contype[0] == geom.conaffinity[0] == 0


def test_task99_blocks_are_supported_by_the_mat_after_reset():
    sim = Simulation()
    male, female = (sim.data.body(name) for name in ('male', 'female'))
    # Resting pose with the CAD chamfers, within 0.5 mm and 2 deg of the camera fit
    # (xy 0.0847, -0.0265; axis -0.520, 0.806, -0.282) made with box-only parts.
    assert male.xpos[:2] == pytest.approx([0.0845025, -0.0261941])
    assert np.linalg.norm(male.xpos[:2] - [0.0847, -0.0265]) < 0.0005
    axis = male.xmat.reshape(3, 3)[:, 2]
    assert np.degrees(np.arccos(axis @ np.array([-0.520, 0.806, -0.282]) / np.linalg.norm(
        [-0.520, 0.806, -0.282]))) < 2.0
    assert female.xpos[:2] == pytest.approx([0.0028, -0.0707])
    assert female.xmat[8] == pytest.approx(1.)
    initial = np.stack([male.xpos, female.xpos])
    for _ in range(250):
        sim.step()
    mat = sim.model.geom('mat').id
    support = {sim.model.geom_bodyid[g] for contact in sim.data.contact[:sim.data.ncon]
               if mat in contact.geom for g in contact.geom if g != mat}
    assert {male.id, female.id} <= support
    assert np.stack([male.xpos, female.xpos]) == pytest.approx(initial, abs=0.0003)


def test_replay_residual_search_reports_actual_insertion_pose_and_sim_time(tmp_path):
    from omx_simulation.learning import insertion, train

    sim = Simulation()
    assert not insertion(sim)[1]
    pos, quat = sim.data.body('female').xpos.copy(), sim.data.body('female').xquat.copy()
    upside_down = np.zeros(4)
    mujoco.mju_mulQuat(upside_down, quat, np.array([0., 1., 0., 0.]))
    male = sim.model.joint('male').qposadr[0]
    sim.data.qpos[male:male + 7] = [*pos[:2], pos[2] + .037, *upside_down]
    mujoco.mj_forward(sim.model, sim.data)
    assert insertion(sim)[1]
    sim.reset()
    track = Track([0., .1], np.stack([sim.state(), sim.state()]))
    episode = Episode(track, track, 0., .1, 'test')
    output = tmp_path / 'residual'
    report = train(sim, episode, output, iterations=1, candidates=4, steps=2, hz=20,
                   limit_rad=.1, seed=12)
    assert report['best_return'] >= report['baseline_return']
    assert report['clock_type'] == 'simulation'
    assert len(report['actions_rad']) == 2
    assert (output / 'report.json').is_file()


def test_act_stop_saves_only_completed_steps(monkeypatch, tmp_path):
    from contextlib import nullcontext
    from io import BytesIO
    from omx_simulation import replay
    from omx_simulation.policy import closed_loop

    class Policy:
        """A deterministic policy for the cancellation regression."""

        cameras = {'observation.images.rgb.camera3': (3, 480, 640)}
        calls = 0

        def action(self, state, images):
            """Hold the measured pose."""
            self.calls += 1
            return np.asarray(state)

    output = BytesIO()
    policy = Policy()
    sim = Simulation()
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    monkeypatch.setattr(mujoco, 'Renderer', lambda *args, **kwargs: nullcontext(object()))
    monkeypatch.setattr(replay, 'render_camera', lambda *args: frame)
    monkeypatch.setattr(replay, 'video_writer', lambda *args: nullcontext(output))
    report = closed_loop(policy, sim, {'observation.images.rgb.camera3': 'camera3'},
                         20, 10, tmp_path / 'act.mp4', stop_requested=lambda: policy.calls == 2)
    assert policy.calls == 2
    assert len(report['actions_rad']) == len(report['states_rad']) == 1
    assert len(output.getvalue()) == frame.nbytes
    assert sim.data.time == pytest.approx(.05)


def test_camera_preview_keeps_camera_numbers_and_reuses_rgb_inputs(tmp_path):
    import cv2
    from omx_simulation.camera_preview import CameraPreview

    rgb = [np.full((240, 320, 3), color, dtype=np.uint8)
           for color in ((230, 0, 0), (0, 230, 0), (0, 0, 230), (170, 170, 170))]
    images = dict(zip(('wrist_left', 'wrist_right', 'camera3', 'camera4'), rgb))
    path = tmp_path / 'camera-preview.png'
    with CameraPreview(Simulation(), tmp_path) as preview:
        preview.capture(images)
        assert not path.exists()
        (tmp_path / 'camera-preview.request').touch()
        preview.capture(images)
        assert preview.renderer is None
    bgr = cv2.imread(str(path))
    assert bgr.shape == (480, 640, 3)
    np.testing.assert_array_equal(bgr[120::240, 160::320].reshape(4, 3)[:, ::-1],
                                  [frame[0, 0] for frame in rgb])


@pytest.mark.parametrize('cameras', [
    ('overview',),
    ('wrist_left', 'wrist_right', 'camera3', 'camera4'),
])
def test_replay_single_file_only_saves_the_requested_mp4(monkeypatch, tmp_path, cameras):
    from contextlib import nullcontext
    from omx_simulation import replay

    sim = Simulation()
    track = Track([0., .1], np.stack([sim.state(), sim.state()]))
    episode = Episode(track, track, 0., .1, 'test')
    session = Replay(sim, episode, 'state')
    frame = np.zeros((48, 64, 3), dtype=np.uint8)
    monkeypatch.setattr(mujoco, 'Renderer', lambda *args, **kwargs: nullcontext(object()))
    monkeypatch.setattr(replay, 'render_camera', lambda *args: frame)

    target = tmp_path / 'requested.mp4'
    report = replay.export(session, target, cameras, 20, 1, 64, 48, single_file=True)
    assert report['files'][target.name]['nb_frames'] == '2'
    assert list(tmp_path.iterdir()) == [target]
    original = target.read_bytes()
    with pytest.raises(FileExistsError):
        replay.export(session, target, cameras, 20, 1, 64, 48, single_file=True)
    assert target.read_bytes() == original


def test_irregular_sample_and_action_replay():
    times = [0.0, 0.05, 0.124]
    sim = Simulation()
    home = sim.state()
    q = np.array([home, home + 0.02, home + 0.05])
    state = Track(times, q)
    action = Track(times, q)
    episode = Episode(state, action, 0.0, 0.124, 'test')
    snap = Replay(sim, episode, 'state')
    snap.sample(0.087)
    assert sim.state() == pytest.approx(home + 0.035)
    act = Replay(sim, episode, 'action')
    act.sample(0.124)
    assert act.steps == 62
    assert sim.data.time == pytest.approx(0.124)
    assert np.isfinite(sim.state()).all()
    assert not np.array_equal(sim.state(), q[-1])
    act.sample(0.04)
    assert act.steps == 20
    assert sim.data.time == pytest.approx(0.04)
    commands = q.copy()
    commands[:, -1] -= 1.
    raw = Replay(sim, Episode(state, Track(times, commands), 0.0, 0.124, 'test'),
                 'action_qpos')
    assert sim.state() == pytest.approx(commands[0])
    raw.sample(0.087)
    assert sim.state() == pytest.approx(commands[1])
    assert sim.data.qpos[sim.mimic[-1]] == pytest.approx(-commands[1, -1])
    assert sim.data.ctrl[sim.actuators[-1]] == 0.
    assert raw.steps == 0
    with pytest.raises(ValueError, match='increasing timestamps'):
        Track([0.1, 0.1], q[:2])


def test_configured_camera_conversion():
    config = read_config()
    config['cameras']['camera3'].update({
        'optical_rotation': [[1, 0, 0], [0, -1, 0], [0, 0, -1]],
        'resolution': [640, 480],
        'intrinsics_px': [[430, 0, 330], [0, 440, 220], [0, 0, 1]],
    })
    sim = Simulation(config=config)
    camera = sim.model.camera('camera3')
    assert sim.model.cam_intrinsic[camera.id][:2] == pytest.approx(np.array([430, 440]) / 640)
    assert sim.model.cam_intrinsic[camera.id][2:] == pytest.approx(np.array([-10.5, 19.5]) / 640)
    assert sim.data.cam_xmat[camera.id].reshape(3, 3) == pytest.approx(np.eye(3))


def test_wrist_cameras_match_original_lens_geometry():
    sim = Simulation()
    stl_lens_center_m = np.array([0.049653595, 0, 0.035147861])
    for side in ('left', 'right'):
        name = f'wrist_{side}'
        # The right lens uses the wrist-video measurement, a few mm from the STL center.
        lens_center_m = np.asarray(sim.config['cameras'][name]['pos'])
        assert np.linalg.norm(lens_center_m - stl_lens_center_m) < 0.005
        camera = sim.model.camera(name)
        wrist = sim.model.body(f'{side}/link5')
        assert sim.model.cam_bodyid[camera.id] == wrist.id
        rotation = sim.data.xmat[wrist.id].reshape(3, 3)
        camera_forward = -sim.data.cam_xmat[camera.id].reshape(3, 3)[:, 2]
        assert sim.data.cam_xpos[camera.id] == pytest.approx(
            sim.data.xpos[wrist.id] + rotation @ lens_center_m)
        optical = np.asarray(sim.config['cameras'][name]['optical_rotation'])
        assert camera_forward == pytest.approx(rotation @ optical[:, 2], abs=1e-7)
        for suffix in ('housing', 'mount'):
            assert mujoco.mj_name2id(sim.model, mujoco.mjtObj.mjOBJ_GEOM,
                                     f'{name}_{suffix}') == -1


def test_wrist_distortion_preserves_corner_rays():
    import cv2
    from omx_simulation.replay import _distortion_map

    corners = np.array([[0, 0], [639, 0], [0, 479], [639, 479]])
    cameras = read_config()['cameras']
    for name in ('wrist_left', 'wrist_right'):
        config = cameras[name]
        k = np.asarray(config['intrinsics_px'])
        distortion = tuple(config['distortion'])
        scale, mapping = _distortion_map(640, 480, 640, 480, tuple(k.ravel()), distortion)
        assert scale > 1
        mapped = mapping[corners[:, 1], corners[:, 0]]
        assert mapped.min(axis=0) == pytest.approx([0, 0], abs=1e-4)
        assert mapped.max(axis=0) == pytest.approx([639, 479], abs=1e-4)
        normalized = scale * (mapped - k[:2, 2]) / k.diagonal()[:2]
        rays = np.column_stack((normalized, np.ones(4)))
        projected, _ = cv2.projectPoints(rays, np.zeros(3), np.zeros(3), k,
                                         np.asarray(distortion))
        assert projected.reshape(-1, 2) == pytest.approx(corners, abs=1e-4)


def test_fixed_camera_lenses_do_not_occlude_optical_origins():
    from omx_simulation.scene import CAMERA_PROP_GROUP

    sim = Simulation()
    for name in ('camera3', 'camera4'):
        camera = sim.model.camera(name)
        forward = -sim.data.cam_xmat[camera.id].reshape(3, 3)[:, 2]
        for suffix in ('lens_barrel', 'lens_glass'):
            geom = sim.model.geom(f'{name}_{suffix}')
            assert geom.type[0] == mujoco.mjtGeom.mjGEOM_CYLINDER
            assert geom.group[0] == CAMERA_PROP_GROUP
            assert geom.contype[0] == geom.conaffinity[0] == 0
            distance = (sim.data.geom_xpos[geom.id] - sim.data.cam_xpos[camera.id]) @ forward
            assert distance + geom.size[1] < 0
        glass = sim.model.geom(f'{name}_lens_glass')
        housing = sim.model.geom(f'{name}_housing')
        protrusion = (sim.data.geom_xpos[glass.id] - sim.data.geom_xpos[housing.id]) @ forward
        assert protrusion + glass.size[1] - housing.size[2] == pytest.approx(0.010)
        adapter = sim.model.geom(f'{name}_stand_2')
        normal = sim.data.geom_xmat[housing.id].reshape(3, 3)[:, 2]
        axis = sim.data.geom_xmat[adapter.id].reshape(3, 3)[:, 2]
        assert abs(normal @ axis) == pytest.approx(1.0)
        rear = sim.data.geom_xpos[housing.id] + housing.size[2] * normal
        assert np.linalg.norm(np.cross(rear - sim.data.geom_xpos[adapter.id], axis)) < 1e-9


def test_mat_shadows_are_faint_render_only_and_follow_the_arms():
    sim = Simulation()
    assert sim.model.nlight == 1
    assert not sim.model.light_castshadow.any()
    scene = mujoco.MjvScene(sim.model, maxgeom=80)
    initial_state = sim.data.qpos.copy()
    sim.add_mat_shadows(scene)
    assert 0 < scene.ngeom <= 36
    geoms = scene.geoms[:scene.ngeom]
    assert all(geom.category == mujoco.mjtCatBit.mjCAT_DECOR for geom in geoms)
    assert all(0 < geom.rgba[3] < .05 for geom in geoms)
    np.testing.assert_array_equal(sim.data.qpos, initial_state)
    center = geoms[0].pos.copy()
    position = sim.state()
    position[0] += .12
    sim.set_state(position)
    scene.ngeom = 0
    sim.add_mat_shadows(scene)
    assert not np.allclose(scene.geoms[0].pos, center)


def test_camera_image_response():
    from omx_simulation.replay import apply_camera_appearance

    image = np.array([[[40, 90, 180], [64, 64, 64]]], dtype=np.uint8)
    settings = {'exposure_ev': 0, 'contrast': 1, 'white_balance_rgb': [1, 1, 1]}
    np.testing.assert_array_equal(apply_camera_appearance(image, settings), image)
    bright = apply_camera_appearance(image, dict(settings, exposure_ev=1))
    assert np.all(bright > image)
    balanced = apply_camera_appearance(image, dict(settings, white_balance_rgb=[1.25, 1, .8]))
    assert np.all(balanced[:, :, 0] > image[:, :, 0])
    assert np.all(balanced[:, :, 2] < image[:, :, 2])


def test_default_mat_repeat_has_matching_edges_and_no_baked_color():
    from omx_simulation.scene import PACKAGE
    import cv2

    tile = cv2.imread(str(PACKAGE / 'assets/mat_repeat.png'), cv2.IMREAD_COLOR)
    assert tile is not None
    np.testing.assert_array_equal(tile[..., 0], tile[..., 1])
    np.testing.assert_array_equal(tile[..., 1], tile[..., 2])
    assert not np.array_equal(tile, tile[::-1, ::-1])
    np.testing.assert_array_equal(tile[0], tile[-1])
    np.testing.assert_array_equal(tile[:, 0], tile[:, -1])
    for samples in (tile[..., 0], tile[..., 0].T):
        values = samples.astype(float)
        entering = values[:, 1] - values[:, 0]
        leaving = values[:, -1] - values[:, -2]
        assert np.abs(entering - leaving).mean() <= np.abs(np.diff(values, n=2)).mean()
    sim = Simulation()
    texture = sim.model.texture('mat_surface')
    assert texture.width[0] == texture.height[0] == tile.shape[0]
    assert sim.model.material('mat_surface').texrepeat == pytest.approx([26, 20])


def test_environment_uses_independent_policy_clock():
    from omx_simulation.environment import AssemblyEnvironment, residual_action

    sim = Simulation()

    def evaluate(local_sim):
        return 0.0, False, False, {'sim_time_s': local_sim.data.time}

    env = AssemblyEnvironment(sim, 0.025, evaluate=evaluate)
    start = env.reset()['observation.state']
    action = residual_action(start, np.ones(12), 0.01)
    assert action == pytest.approx(start + 0.01)
    obs, _, terminated, truncated, info = env.step(action)
    assert obs['observation.state'].shape == (12,)
    assert not terminated and not truncated
    assert info['sim_time_s'] == pytest.approx(0.024)
    assert env.step(action)[-1]['sim_time_s'] == pytest.approx(0.05)


def test_mp4_presentation_duration(tmp_path):
    import json
    import subprocess

    from omx_simulation.replay import video_writer

    path = tmp_path / 'three.mp4'
    pixels = np.zeros((32, 48, 3), dtype=np.uint8)
    with video_writer(path, 48, 32, 20) as stream:
        for color in (20, 100, 240):
            pixels[:] = color
            stream.write(pixels.tobytes())
    output = subprocess.check_output(
        ['ffprobe', '-v', 'error', '-select_streams', 'v:0',
         '-show_entries', 'stream=duration,nb_frames', '-of', 'json', str(path)], text=True)
    result = json.loads(output)['streams'][0]
    assert int(result['nb_frames']) == 3
    assert float(result['duration']) == pytest.approx(0.15)


def test_reproduction_runs_three_modes_and_reports_grasp_error(tmp_path):
    import csv
    import json
    from omx_simulation.reproduction import grasp_events, reproduce

    sim = Simulation()
    times = np.linspace(0.0, 1.0, 101)
    q = np.tile([0.0, -1.0, 0.7, 0.3, 0.0, 0.7], 2)
    state = np.tile(q, (len(times), 1))
    # Right gripper closes from 0.7 to 0.05 rad between 0.3 s and 0.5 s.
    state[:, 11] = np.interp(times, [0.0, 0.3, 0.5, 1.0], [0.7, 0.7, 0.05, 0.05])
    action = state.copy()
    action[:, 11] = np.interp(times, [0.0, 0.3, 0.5, 1.0], [0.7, 0.7, -0.2, -0.2])
    episode = Episode(Track(times, state), Track(times, action), 0.0, 1.0, 'test')
    events = grasp_events(episode, 'right')
    assert len(events) == 1
    assert 0.3 <= events[0]['close_start_s'] < events[0]['half_closed_s'] < 0.5
    assert events[0]['settled_s'] == pytest.approx(0.5, abs=0.02)
    summary = reproduce(sim, episode, tmp_path / 'out', rate_hz=20)
    for mode in Replay.MODES:
        with (tmp_path / 'out' / f'replay_{mode}.csv').open() as file:
            rows = list(csv.DictReader(file))
        assert len(rows) == 20
        # Simulated joints are the recorded joints plus the configured zero offsets.
        offset = sim.config['replay_calibration']['joint_offsets_rad']['right.joint2']
        assert float(rows[0]['sim.right.joint2']) == pytest.approx(-1.0 + offset, abs=0.02)
    # Recorded negative gripper commands lie outside the MJCF range. The calibrated aperture
    # map brings them inside, so only an uncalibrated scene clips them.
    assert summary['joint_audit']['right.gripper_joint_1']['action_samples_outside_range'] > 0
    assert summary['replay_metrics']['action']['actuator_clipped_steps'] == 0
    config = read_config()
    config.pop('replay_calibration')
    raw = reproduce(Simulation(config=config), episode, tmp_path / 'raw', rate_hz=20)
    assert raw['replay_metrics']['action']['actuator_clipped_steps'] > 0
    assert set(summary['grasp_error']) == set(Replay.MODES)
    assert (tmp_path / 'out' / 'tcp_xyz.png').is_file()
    json.loads((tmp_path / 'out' / 'summary.json').read_text())


def test_touch_session_recovers_simulated_joint_offsets():
    from omx_simulation.joints import CHANNELS
    from omx_simulation.reproduction import shifted_episode
    from omx_simulation.touch_calibration import detect_touches, plan, solve

    # Synthetic recovery check on the original MJCF finger contacts and zero calibration.
    config = {k: v for k, v in read_config().items() if k not in (
        'finger_contact_model', 'contact_impratio', 'contact_noslip_iterations', 'finger_pad',
        'replay_calibration')}
    sim = Simulation(config=config)
    truth = {'right.joint2': 0.08, 'right.joint3': 0.07, 'right.joint4': 0.10}
    index = [CHANNELS.index(name) for name in truth]
    poses = [p for p in plan(sim, 'right')['poses'] if p['usable']]
    assert len(poses) == 27
    rng = np.random.default_rng(3)
    home = sim.state()
    keys, t = [], 0.0
    for pose in poses:
        q = home.copy()
        for joint, value in pose['joints_rad'].items():
            q[CHANNELS.index(f'right.{joint}')] = value
        # Encoders report the true pose minus the zero offset, with ~1 tick of noise.
        q[index] -= list(truth.values())
        q[index] += rng.normal(0, 0.0015, 3)
        keys += [(t, home), (t + 1.0, q), (t + 2.5, q)]
        t += 3.5
    # Real sessions start and end at the rest pose, which is not a touch.
    keys += [(t, home), (t + 1.0, home)]
    t += 1.0
    times = np.arange(0.0, t, 0.01)
    key_t = np.array([k[0] for k in keys])
    key_q = np.array([k[1] for k in keys])
    values = np.column_stack([np.interp(times, key_t, key_q[:, i]) for i in range(12)])
    episode = Episode(Track(times, values), Track(times, values), 0.0, times[-1], 'test')
    touches = detect_touches(sim, episode, 'right')
    assert len(touches) == 27
    result = solve(sim, touches, 'right')
    for name, value in truth.items():
        assert result['estimate'][name] == pytest.approx(value, abs=0.012)
    assert result['residual_rms_after_m'] < 0.002 < result['residual_rms_before_m']
    shifted = shifted_episode(episode, truth)
    assert shifted.state.values[:, index] - episode.state.values[:, index] == pytest.approx(
        np.tile(list(truth.values()), (len(times), 1)))


def test_recorded_layouts_map_task7_onto_task5_and_task6_episodes():
    from omx_simulation.block_layouts import BASE_SCENE, recorded_layout_config
    base = read_config(BASE_SCENE)
    first = recorded_layout_config('Task_7:0')
    assert first == recorded_layout_config('Task_5:0')
    assert recorded_layout_config('Task_7:54') == recorded_layout_config('Task_6_left_U:0')
    assert recorded_layout_config('Task_7:104') == recorded_layout_config('Task_6:50')
    assert {k for k in base if base[k] != first[k]} == {'parts'}
    for part in first['parts'].values():
        assert set(part) == {'xy_m', 'origin_height_above_mat_m', 'quat_wxyz'}
        assert np.linalg.norm(part['quat_wxyz']) == pytest.approx(1, abs=1e-6)
    # Task 5's socket matches the hand-checked camera fit before the outcome shift.
    female = np.array(first['parts']['female']['xy_m'])
    assert np.linalg.norm(female - [0.0031535, -0.0709998]) < 0.001


@pytest.mark.parametrize('selection, message', [
    ('Task_7:52', 'touching'), ('Task_7:105', 'no episode'), ('Task_7', 'Task_7:12'),
    ('Task_9:0', 'No single'), (':3', 'No single'), ('Task_5:x', 'Task_7:12'),
])
def test_recorded_layouts_reject_unknown_or_unmeasured_episodes(selection, message):
    from omx_simulation.block_layouts import recorded_layout_config
    with pytest.raises(ValueError, match=message):
        recorded_layout_config(selection)
