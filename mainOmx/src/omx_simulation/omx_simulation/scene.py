"""Build the square assembly task from the local ROBOTIS MJCF and supplied CAD."""
import json
from pathlib import Path

import mujoco
import numpy as np

from .joints import CHANNELS, SIDES

SOURCE_ROOT = Path(__file__).resolve().parents[1]
PACKAGE = (SOURCE_ROOT if (SOURCE_ROOT / 'configs/scene.json').is_file() else
           Path(__file__).resolve().parents[4] / 'share/omx_simulation')
DESCRIPTION = PACKAGE.parent / 'open_manipulator/open_manipulator_description'
BOX = mujoco.mjtGeom.mjGEOM_BOX
MESH = mujoco.mjtGeom.mjGEOM_MESH
CAMERA_PROP_GROUP = 4


def read_config(path=PACKAGE / 'configs/scene.json'):
    """Read SI geometry and provisional camera settings."""
    return json.loads(Path(path).read_text())


def stl_vertices(path):
    """Read vertices from the binary STL format used by the local assets."""
    dtype = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('flag', '<u2')])
    with Path(path).open('rb') as file:
        file.seek(80)
        count = int.from_bytes(file.read(4), 'little')
        data = file.read()
    if count == 0 or len(data) != count * dtype.itemsize:
        raise ValueError(f'Invalid binary STL: {path.name}')
    return np.frombuffer(data, dtype=dtype)['vertices'].reshape(-1, 3)


def box(body, name, size, pos, color, **kwargs):
    """Add a box specified by full SI extents."""
    return body.add_geom(name=name, type=BOX, size=np.asarray(size) / 2, pos=pos,
                         rgba=color, **kwargs)


# Fallback for scene files from before the Task_99 part placement calibration.
LEGACY_PART_XY_M = {'male': (0.086, 0.025), 'female': (-0.017, -0.023)}


def add_socket_meshes(spec, path):
    """Split the socket STL into white surfaces and the marked entry bevel."""
    triangles = stl_vertices(path).reshape(-1, 3, 3)
    xy_max = np.abs(triangles[..., :2]).max(axis=(1, 2))
    # Match the 1.6 mm tall angled lead-in from the current CAD, in STL millimeters.
    z = triangles[..., 2]
    bevel = (xy_max <= 8.551) & np.isclose(z.min(axis=1), 25.4) & np.isclose(z.max(axis=1), 27.)
    for name, mask in ((path.stem, ~bevel), ('socket_bevel', bevel)):
        vertices, faces = np.unique(triangles[mask].reshape(-1, 3), axis=0, return_inverse=True)
        spec.add_mesh(name=name, uservert=vertices.ravel(), userface=faces.ravel(),
                      scale=[0.001] * 3, inertia=mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL)


PART_SOLMIX = 1000.0
PART_COLLISION_KEYS = {'chamfers', 'friction', 'solref', 'solimp', 'source', 'status'}
# CAD chamfers in STL millimeters: the male tip and the female entry lead-in.
PEG_HALF_MM, PEG_TIP_HALF_MM, PEG_SHOULDER_MM, PEG_TOP_MM = 7.0, 5.81, 24.5, 26.0
SOCKET_HALF_MM, SOCKET_ENTRY_HALF_MM, SOCKET_BEVEL_MM, SOCKET_TOP_MM = 7.25, 8.551, 25.4, 27.0


def solver_parameters(values, name, size):
    """Validate a contact solref or solimp list from a scene file."""
    array = np.asarray(values, float)
    if array.shape != (size,) or not np.isfinite(array).all():
        raise ValueError(f'Part collision {name} needs {size} finite values')
    return array


def part_collision(settings):
    """Validate the optional part collision shape and stiffness settings."""
    if settings is None:
        return False, {}
    if not isinstance(settings, dict) or not set(settings) <= PART_COLLISION_KEYS:
        raise ValueError(f'Part collision accepts only {sorted(PART_COLLISION_KEYS)}')
    chamfers = settings.get('chamfers', False)
    if not isinstance(chamfers, bool):
        raise ValueError('Part collision chamfers must be true or false')
    contact = {}
    if 'friction' in settings:
        contact['friction'] = solver_parameters(settings['friction'], 'friction', 3)
        if contact['friction'][0] <= 0 or (contact['friction'] < 0).any():
            raise ValueError('Part collision friction needs positive sliding friction')
    if 'solref' in settings:
        contact['solref'] = solver_parameters(settings['solref'], 'solref', 2)
        if contact['solref'][0] <= 0 or contact['solref'][1] <= 0:
            raise ValueError('Part collision solref needs a positive time constant and damping')
    if 'solimp' in settings:
        contact['solimp'] = solver_parameters(settings['solimp'], 'solimp', 5)
        low, high, width = contact['solimp'][:3]
        if not 0 < low <= high < 1 or width <= 0:
            raise ValueError('Part collision solimp needs 0 < dmin <= dmax < 1 and width > 0')
    if 'solref' in contact or 'solimp' in contact:
        # Rigid PLA dominates the averaged stiffness against the mat and robot links.
        contact['solmix'] = PART_SOLMIX
    return chamfers, contact


def prism(spec, body, name, bottom, top, z_mm, color, **options):
    """Add a convex collision solid between two horizontal outlines in millimeters."""
    vertices = np.vstack([np.c_[bottom, np.full(len(bottom), z_mm[0])],
                          np.c_[top, np.full(len(top), z_mm[1])]]) * 0.001
    spec.add_mesh(name=name, uservert=vertices.ravel())
    return body.add_geom(name=name, type=MESH, meshname=name, rgba=color, **options)


def rectangle(x, y):
    """Return the corners of an axis-aligned rectangle given x and y ranges."""
    return np.array([[x[0], y[0]], [x[1], y[0]], [x[1], y[1]], [x[0], y[1]]])


def add_chamfered_part(spec, body, part, color, opts):
    """Model the CAD tip chamfer and entry lead-in as convex collision solids."""
    if part == 'male':
        height = (PEG_SHOULDER_MM - 9.0) / 1000
        box(body, 'male_peg', [0.014, 0.014, height], [0, 0, 0.009 + height / 2], color, **opts)
        prism(spec, body, 'male_peg_tip', rectangle(*[[-PEG_HALF_MM, PEG_HALF_MM]] * 2),
              rectangle(*[[-PEG_TIP_HALF_MM, PEG_TIP_HALF_MM]] * 2),
              (PEG_SHOULDER_MM, PEG_TOP_MM), color, **opts)
        return
    height = (SOCKET_BEVEL_MM - 9.0) / 1000
    z = 0.009 + height / 2
    inner, entry = SOCKET_HALF_MM, SOCKET_ENTRY_HALF_MM
    for sign, label in ((1, 'positive'), (-1, 'negative')):
        box(body, f'socket_x_{label}', [0.00675, 0.024, height], [sign * 0.010625, 0, z],
            color, **opts)
        box(body, f'socket_y_{label}', [0.0145, 0.00475, height], [0, sign * 0.009625, z],
            color, **opts)
        levels = (SOCKET_BEVEL_MM, SOCKET_TOP_MM)
        prism(spec, body, f'socket_x_{label}_lead_in',
              rectangle(sorted([sign * inner, sign * 14.0]), [-12.0, 12.0]),
              rectangle(sorted([sign * entry, sign * 14.0]), [-12.0, 12.0]), levels, color, **opts)
        prism(spec, body, f'socket_y_{label}_lead_in',
              rectangle([-inner, inner], sorted([sign * inner, sign * 12.0])),
              rectangle([-entry, entry], sorted([sign * entry, sign * 12.0])), levels, color,
              **opts)


def add_parts(spec, mat_z, placement, collision=None):
    """Use solid walls and floor around the open female socket."""
    chamfers, contact = part_collision(collision)
    white = [0.97, 0.97, 0.95, 1]
    matte = {'specular': 0, 'shininess': 0, 'reflectance': 0, 'metallic': 0, 'roughness': 1}
    spec.add_material(name='pla_white', rgba=white, **matte)
    spec.add_material(name='pla_marker', rgba=[0.09, 0.09, 0.09, 1], **matte)
    for part, previous_xy in LEGACY_PART_XY_M.items():
        pose = placement.get(part, {})
        x, y = pose.get('xy_m', previous_xy)
        z = mat_z + pose.get('origin_height_above_mat_m', 0.0002)
        quat = pose.get('quat_wxyz', [1, 0, 0, 0])
        body = spec.worldbody.add_body(name=part, pos=[x, y, z], quat=quat)
        body.add_freejoint(name=part)
        stem = 'square_male' if part == 'male' else 'square_female_c025'
        mesh_path = PACKAGE / 'assets' / f'{stem}.stl'
        if part == 'male':
            spec.add_mesh(name=stem, file=str(mesh_path), scale=[0.001] * 3)
        else:
            add_socket_meshes(spec, mesh_path)
            body.add_geom(name='socket_bevel_visual', type=MESH, meshname='socket_bevel',
                          material='pla_marker', contype=0, conaffinity=0, mass=0)
        body.add_geom(name=f'{part}_visual', type=MESH, meshname=stem, material='pla_white',
                      contype=0, conaffinity=0, mass=0)
        # Provisional solid material density. Outer corner bevels and lead-in are visual.
        opts = {'group': 3, 'density': 1150, 'friction': [0.7, 0.008, 0.0005], **contact}
        box(body, f'{part}_floor', [0.028, 0.024, 0.009], [0, 0, 0.0045], white, **opts)
        if chamfers:
            add_chamfered_part(spec, body, part, white, opts)
        elif part == 'male':
            box(body, 'male_peg', [0.014, 0.014, 0.017], [0, 0, 0.0175], white, **opts)
        else:
            for sign, label in ((1, 'positive'), (-1, 'negative')):
                box(body, f'socket_x_{label}', [0.00675, 0.024, 0.018],
                    [sign * 0.010625, 0, 0.018], white, **opts)
                box(body, f'socket_y_{label}', [0.0145, 0.00475, 0.018],
                    [0, sign * 0.009625, 0.018], white, **opts)


def camera_axes(camera):
    """Return MuJoCo +X right and +Y up from a look-at definition."""
    forward = np.subtract(camera['target'], camera['pos'])
    forward /= np.linalg.norm(forward)
    right = np.cross(forward, camera['up'])
    right /= np.linalg.norm(right)
    return np.r_[right, np.cross(right, forward)]


def mount_camera(body, name, camera):
    """Mount a look-at camera or consume explicit local OpenCV extrinsics."""
    if 'optical_rotation' not in camera:
        return body.add_camera(name=name, pos=camera['pos'], fovy=camera['fovy'],
                               xyaxes=camera_axes(camera))
    optical = np.asarray(camera['optical_rotation'], dtype=float).reshape(3, 3)
    # Optical +Y is down and +Z is forward. MuJoCo uses +Y up and -Z forward.
    axes = np.r_[optical[:, 0], -optical[:, 1]]
    k = np.asarray(camera['intrinsics_px'], dtype=float).reshape(3, 3)
    width, height = camera['resolution']
    return body.add_camera(name=name, pos=camera['pos'], xyaxes=axes,
                           resolution=[width, height], sensor_size=[1.0, height / width],
                           focal_pixel=[k[0, 0], k[1, 1]],
                           principal_pixel=[(width - 1) / 2 - k[0, 2], (height - 1) / 2 - k[1, 2]])


def add_scene_lighting(spec, config):
    """Light the scene with a diffuse ceiling fixture or legacy light samples."""
    ceiling = config.get('ceiling_lighting')
    if ceiling is None:
        spec.worldbody.add_light(pos=[0, -0.15, 0.9], dir=[0, 0.15, -1],
                                 type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
                                 diffuse=[0.63] * 3, castshadow=True)
        return
    spec.visual.headlight.active = 0
    if 'position_m' in ceiling:
        spec.worldbody.add_light(
            name='ceiling_diffuser', pos=ceiling['position_m'], dir=[0, 0, -1],
            type=mujoco.mjtLightType.mjLIGHT_SPOT, cutoff=70, exponent=0,
            castshadow=False, ambient=[ceiling['ambient']] * 3,
            diffuse=[ceiling['diffuse']] * 3, specular=[0.015] * 3)
        return
    spec.visual.quality.shadowsize = 1024
    count = 2 * len(ceiling['panel_centers_m'])
    span = ceiling['panel_width_m'] / 4
    for panel, (x, y, z) in enumerate(ceiling['panel_centers_m']):
        for sample, shift in enumerate((-span, span)):
            spec.worldbody.add_light(
                name=f'ceiling_{panel}_{sample}', pos=[x + shift, y, z], dir=[0, 0, -1],
                type=mujoco.mjtLightType.mjLIGHT_SPOT, cutoff=70, exponent=0,
                castshadow=True, ambient=[ceiling['ambient'] / count] * 3,
                diffuse=[ceiling['diffuse'] / count] * 3, specular=[0.015 / count] * 3)


def add_classroom(spec, room, table_size):
    """Add the background, floor and desk scenery without collision geometry."""
    props = {'contype': 0, 'conaffinity': 0}
    decor = spec.worldbody.add_body(name='classroom')
    lower, upper = np.asarray(room['bounds_xy_m'])
    cx, cy = (lower + upper) / 2
    width, depth = upper - lower
    floor_z = room['floor_z_m']
    spec.add_texture(name='classroom_background', type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
                     builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT, width=8, height=8,
                     rgb1=room['background_rgb'])
    floor = np.asarray(room['floor_rgb'])
    box(decor, 'classroom_floor', [width, depth, .04],
        [cx, cy, floor_z - .02], [*floor, 1], **props)
    joint = [*(floor * .91), 1]
    for index, x in enumerate(np.arange(lower[0] + .30, upper[0], .60)):
        box(decor, f'classroom_floor_joint_x_{index}', [.003, depth, .0004],
            [x, cy, floor_z], joint, **props)
    for index, y in enumerate(np.arange(lower[1] + .30, upper[1], .60)):
        box(decor, f'classroom_floor_joint_y_{index}', [width, .003, .0004],
            [cx, y, floor_z], joint, **props)

    table_width, table_depth, table_thickness = table_size
    desk_depth = .53
    desk_y = -table_depth / 2 - desk_depth / 2 - .005
    box(decor, 'classroom_adjacent_desk', [1.30, desk_depth, .024],
        [0, desk_y, -.016], [*room['desk_rgb'], 1], **props)
    steel = [0.54, 0.55, 0.55, 1]
    for label, y, spans, underside in (
            ('workbench', 0, [table_width / 2 - .043, table_depth / 2 - .044],
             -table_thickness),
            ('adjacent_desk', desk_y, [.59, desk_depth / 2 - .044], -.028)):
        span_x, span_y = spans
        for index, (dx, dy) in enumerate(((-span_x, -span_y), (-span_x, span_y),
                                         (span_x, -span_y), (span_x, span_y))):
            box(decor, f'classroom_{label}_leg_{index}', [.035, .035, underside - floor_z],
                [dx, y + dy, (floor_z + underside) / 2], steel, **props)


class Simulation:
    """Own model and data and expose named, in-process state and control."""

    def __init__(self, description=DESCRIPTION, config=None, calibration=False, texture=None):
        self.config = read_config() if config is None else config
        self.description = Path(description)
        if self.description == DESCRIPTION and not DESCRIPTION.is_dir():
            from ament_index_python.packages import get_package_share_directory
            self.description = Path(get_package_share_directory('open_manipulator_description'))
        spec = self._build(calibration, texture)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.joints = [self.model.joint(channel.replace('.', '/')).id for channel in CHANNELS]
        self.qpos = self.model.jnt_qposadr[self.joints]
        self.actuators = [self.model.actuator(channel.replace('.', '/')).id
                          for channel in CHANNELS]
        motor_model = self.config.get('motor_model', 'legacy')
        self.motors = None
        if motor_model == 'omx_f_datasheet':
            from .dynamixel import OmxFollowerMotors
            self.motors = OmxFollowerMotors(self.model, self.actuators,
                                            self.config.get('motor_servo'))
        elif 'motor_servo' in self.config:
            raise ValueError('Motor servo settings require the omx_f_datasheet motor model')
        elif motor_model != 'legacy':
            raise ValueError(f'Unknown motor model: {motor_model}')
        self.mimic = [self.model.joint(f'{side}/gripper_joint_2').qposadr[0] for side in SIDES]
        self._shadow_light = self.config.get('ceiling_lighting', {})
        self._shadow_links = [
            [self.model.body(f'{side}/{name}').id
             for name in ('link2', 'link3', 'link4', 'end_effector_link')]
            for side in SIDES
        ]
        self._mat = self.model.geom('mat')
        self.reset()

    def add_mat_shadows(self, scene):
        """Draw faint arm projections in one render, using visual geoms only."""
        opacity = self._shadow_light.get('ground_shadow_opacity', 0.0)
        if not opacity:
            return
        light = np.asarray(self._shadow_light['position_m'])
        mat_z = self._mat.pos[2] + self._mat.size[2]
        for links in self._shadow_links:
            points = self.data.xpos[links] - light
            xy = light[:2] + points[:, :2] * ((mat_z - light[2]) / points[:, 2, None])
            for start, end in zip(xy[:-1], xy[1:]):
                center = (start + end) / 2
                room = self._mat.size[:2] - np.abs(center - self._mat.pos[:2])
                if room.min() <= 0:
                    continue
                direction = end - start
                angle = np.arctan2(direction[1], direction[0])
                c, s = np.cos(angle), np.sin(angle)
                rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
                radii = np.array([np.linalg.norm(direction) / 2 + 0.04, 0.044])
                extent = np.linalg.norm(rotation[:2, :2] * radii, axis=1)
                fit = min(1.0, float(np.min(room / extent)))
                for index, (scale, weight) in enumerate(zip(
                        (1.0, .88, .76, .64, .52, .40), (.06, .11, .17, .24, .24, .18))):
                    if scene.ngeom >= scene.maxgeom:
                        return
                    geom = scene.geoms[scene.ngeom]
                    rgba = np.array([0, 0, 0, opacity * weight * fit], dtype=np.float32)
                    mujoco.mjv_initGeom(
                        geom, mujoco.mjtGeom.mjGEOM_ELLIPSOID,
                        np.r_[radii * (scale * fit), 0.00005],
                        np.r_[center, mat_z + .0002 + .000015 * index],
                        rotation.ravel(), rgba)
                    geom.category = mujoco.mjtCatBit.mjCAT_DECOR
                    geom.transparent = 1
                    scene.ngeom += 1

    def _build(self, calibration, texture):
        config = self.config
        spec = mujoco.MjSpec()
        spec.modelname = 'omx_square_twin'
        spec.option.timestep = config['timestep_s']
        spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        if 'contact_impratio' in config:
            impratio = float(config['contact_impratio'])
            if not np.isfinite(impratio) or impratio <= 0:
                raise ValueError('Contact impedance ratio must be positive and finite')
            spec.option.impratio = impratio
        if 'contact_noslip_iterations' in config:
            # Post-solve Coulomb projection removes the slow creep of soft frictional contacts.
            noslip = config['contact_noslip_iterations']
            if isinstance(noslip, bool) or not isinstance(noslip, int) or noslip < 0:
                raise ValueError('Contact no-slip iterations must be a non-negative integer')
            spec.option.noslip_iterations = noslip
        spec.visual.global_.offwidth = 1280
        spec.visual.global_.offheight = 960
        spec.stat.extent = 1
        world = spec.worldbody
        width, depth, thickness = config['table_m']
        mat_w, mat_d, mat_z = config['mat_m']
        box(world, 'table', [width, depth, thickness], [0, 0, -thickness / 2],
            [0.79, 0.78, 0.74, 1])
        centered_margin = (width - mat_w) / 2
        mat_x = config.get('mat_left_margin_m', centered_margin) - centered_margin
        mat_rgb = config.get('mat_color_rgb', [0.09, 0.41, 0.46])
        mat = box(world, 'mat', [mat_w, mat_d, mat_z], [mat_x, 0, mat_z / 2],
                  [*mat_rgb, 1], friction=[0.85, 0.01, 0.0005])
        if texture is not None or 'mat_texture_asset' in config:
            use_default = texture is None
            source = PACKAGE / 'assets' / config['mat_texture_asset'] if use_default else texture
            repeat = config['mat_texture_repeat'] if use_default else [12, 8]
            tint = config['mat_texture_tint_rgb'] if use_default else [1, 1, 1]
            spec.add_texture(name='mat_surface', type=mujoco.mjtTexture.mjTEXTURE_2D,
                             file=str(Path(source).resolve()))
            material = spec.add_material(name='mat_surface', rgba=[1, 1, 1, 1],
                                         texrepeat=repeat, specular=0, shininess=0)
            material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = 'mat_surface'
            mat.material = 'mat_surface'
            mat.rgba = [*tint, 1]
        for index, y in enumerate((-0.223, 0.222)):
            box(world, f'tape_{index}', [0.054, 0.028, 0.00015], [0, y, mat_z + 0.0001],
                [0.83, 0.85, 0.82, 1], contype=0, conaffinity=0)
        add_scene_lighting(spec, config)
        arm_xml = self.description / 'mujoco/omx/omx.xml'
        contact_model = config.get('finger_contact_model', 'single_hull')
        if contact_model not in {'single_hull', 'cad_segments'}:
            raise ValueError(f'Unknown finger contact model: {contact_model}')
        if 'finger_pad' in config and contact_model != 'cad_segments':
            raise ValueError('Finger pad material requires the CAD segment finger contacts')
        base_points = stl_vertices(
            self.description / 'meshes/omx_f/follower_01_base.stl') * 0.001
        bottom_z = base_points[:, 2].min()
        bottom_xy = base_points[base_points[:, 2] == bottom_z, :2]
        bottom_center = (bottom_xy.min(axis=0) + bottom_xy.max(axis=0)) / 2
        for side, sign in zip(SIDES, (-1, 1)):
            base = config[f'base_{side}']
            yaw = base['yaw_rad'] + base.get('yaw_offset_rad', 0)
            cosine, sine = np.cos(yaw), np.sin(yaw)
            rotation = np.array([[cosine, sine], [-sine, cosine]])
            if 'center_xy_m' in base:
                # The source MJCF mounts the base STL directly in the link0 frame.
                x, y = np.asarray(base['center_xy_m']) - bottom_center @ rotation
            else:
                # Preserve placement for configurations specified by edge clearances.
                footprint = base_points[:, :2] @ rotation
                edge = footprint[:, 0].min() if sign < 0 else footprint[:, 0].max()
                x = sign * (width / 2 - base['edge_margin_m']) - edge
                rear_y = -depth / 2 + base.get('rear_margin_m', 0) - footprint[:, 1].min()
                y = base.get('y_m', rear_y)
            arm = mujoco.MjSpec.from_file(str(arm_xml))
            arm.meshdir = str(self.description.resolve())
            for key in list(arm.keys):
                arm.delete(key)
            z = mat_z + base.get('mat_z_offset_m', 0.0) - bottom_z
            frame = world.add_frame(pos=[x, y, z],
                                    quat=[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
            spec.attach(arm, prefix=f'{side}/', frame=frame)
            if contact_model == 'cad_segments':
                from .finger_contacts import add_finger_contacts
                add_finger_contacts(spec, side, self.description / 'meshes/omx_f',
                                    config.get('finger_pad'))
            for geom in spec.body(f'{side}/end_effector_link').geoms:
                geom.rgba[3] = 0
        for name, camera in config['cameras'].items():
            body = spec.body(camera['parent']) if 'parent' in camera else world
            camera_model = mount_camera(body, name, camera)
            self._add_camera_housing(body, name, camera, camera_model)
        if calibration:
            self._add_board(world, mat_z)
        add_parts(spec, mat_z, config.get('parts', {}), config.get('part_collision'))
        if 'classroom' in config:
            add_classroom(spec, config['classroom'], config['table_m'])
            spec.stat.center = [0, 0, .12]
        return spec

    @staticmethod
    def _add_camera_housing(body, name, camera, camera_model):
        """Add visual proxies for the fixed cameras and stands."""
        if 'parent' in camera or name in {'overview', 'top'}:
            return
        axes = np.asarray(camera_model.alt.xyaxes)
        backward = np.cross(axes[:3], axes[3:])
        pos = np.asarray(camera['pos'], float)
        black = [0.11, 0.12, 0.13, 1]
        props = {'contype': 0, 'conaffinity': 0, 'mass': 0, 'group': CAMERA_PROP_GROUP}
        size = [0.083, 0.044, 0.032]
        box(body, f'{name}_housing', size, pos + backward * size[2], black,
            xyaxes=axes, **props)
        cylinder = mujoco.mjtGeom.mjGEOM_CYLINDER
        lens_front = pos + backward * 0.006
        lens_rim = pos + backward * 0.007
        body.add_geom(name=f'{name}_lens_barrel', type=cylinder, size=[0.009, 0, 0],
                      fromto=np.r_[lens_rim, pos + backward * (size[2] / 2 + 0.001)],
                      rgba=[0.24, 0.25, 0.26, 1], **props)
        body.add_geom(name=f'{name}_lens_glass', type=cylinder, size=[0.006, 0, 0],
                      fromto=np.r_[lens_front, lens_rim], rgba=[0.11, 0.20, 0.26, 1], **props)
        sign = 1 if name == 'camera3' else -1
        foot = [sign * 0.27, 0.23, 0.004]
        elbow = [sign * 0.30, 0.27, pos[2] * 0.79]
        adapter = pos + backward * 0.077
        end = pos + backward * 0.047
        for i, (a, b) in enumerate(((foot, elbow), (elbow, adapter), (adapter, end))):
            body.add_geom(name=f'{name}_stand_{i}', type=mujoco.mjtGeom.mjGEOM_CAPSULE,
                          fromto=np.r_[a, b], size=[0.006, 0, 0], rgba=black, **props)

    def _add_board(self, world, mat_z):
        board = self.config['board']
        count_x, count_y = board['squares']
        side = board['square_m']
        yaw = board['yaw_rad']
        body = world.add_body(name='calibration_target', pos=[*board['xy_m'], mat_z + 0.0003],
                              quat=[np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])
        box(body, 'paper_a4', [0.297, 0.210, 0.00012], [0, 0, 0],
            [0.94, 0.94, 0.94, 1], contype=0, conaffinity=0)
        for x in range(count_x):
            for y in range(count_y):
                if (x + y) % 2 == 0:
                    box(body, f'checker_{x}_{y}', [side, side, 0.00004],
                        [(x - (count_x - 1) / 2) * side, (y - (count_y - 1) / 2) * side, 0.0001],
                        [0.025, 0.025, 0.025, 1], contype=0, conaffinity=0)

    def reset(self, positions=None):
        """Reset physical state and optionally set an initial measured pose."""
        mujoco.mj_resetData(self.model, self.data)
        if positions is None:
            positions = np.tile([0, -1.0, 0.7, 0.3, 0, 0.4], 2)
        self.set_state(positions)

    def set_state(self, positions):
        """Apply measured positions exactly for kinematic replay."""
        q = np.asarray(positions, float)
        if q.shape != (12,) or not np.isfinite(q).all():
            raise ValueError('Expected twelve finite positions in radians')
        self.data.qpos[self.qpos] = q
        self.data.qpos[self.mimic] = -q[[5, 11]]
        self.data.qvel[:] = 0
        target = self.set_action(q)
        if self.motors is not None:
            self.motors.reset(target, self.data.time)
        mujoco.mj_forward(self.model, self.data)

    def set_action(self, positions):
        """Apply position targets through the original simulated actuator limits."""
        q = np.asarray(positions, float)
        if q.shape != (12,) or not np.isfinite(q).all():
            raise ValueError('Expected twelve finite position commands in radians')
        low, high = self.model.actuator_ctrlrange[self.actuators].T
        target = np.clip(q, low, high)
        self.data.ctrl[self.actuators] = target
        if self.motors is not None:
            self.motors.set_target(target, self.data.time)
        return target

    def state(self):
        """Read simulated joint positions in dataset order."""
        return self.data.qpos[self.qpos].copy()

    def step(self):
        """Advance one physics timestep."""
        if self.motors is not None:
            self.motors.prepare_step(self.data)
        mujoco.mj_step(self.model, self.data)
