"""
Turn the mbot_description URDF into a Gazebo-ready URDF (DESIGN.md section 7.2).

``inject`` keeps every existing link and joint name and adds inertials,
corrected collisions, a frictionless caster, wheel joint limits, the Gazebo
Harmonic systems and sensors, and a per-seed perturbation of the true wheel
radii and track. robot_state_publisher keeps using the original description.
"""

from __future__ import annotations

import argparse
from collections.abc import Mapping
from dataclasses import dataclass, fields, replace
import math
from pathlib import Path
import random
import sys
import xml.etree.ElementTree as ET

# Nominal geometry (firmware mbot_classic_config.h).
WHEEL_RADIUS = 0.04183
BASE_RADIUS = 0.085                  # half track

CHASSIS_MASS = 1.0
CHASSIS_SIZE = (0.195, 0.13, 0.08)  # front face at x 0.065 covers the camera (x 0.0575)
CHASSIS_XYZ = (-0.0325, 0.0, 0.01)   # in base_link, spans x -0.13 .. 0.065
WHEEL_MASS = 0.05
WHEEL_WIDTH = 0.024
CASTER_MASS = 0.01
CASTER_RADIUS = 0.012
CASTER_XYZ = (-0.11, 0.0, -0.030)    # in base_link
CAMERA_GZ_MASS = 0.001               # massless links would be dropped by the SDF converter
DEFAULT_MASS = 0.01                  # for other links with geometry and no inertial
LIDAR_VISUAL_RADIUS = 0.035
LIDAR_VISUAL_LENGTH = 0.03

WHEEL_EFFORT = 10.0                  # N m
WHEEL_VELOCITY = 40.0                # rad/s
WHEEL_DAMPING = 0.001                # N m s/rad
WHEEL_MU, CASTER_MU = 1.0, 0.0

BASE_FOOTPRINT, BASE_LINK, LIDAR_LINK = 'base_footprint', 'base_link', 'lidar_link'
LEFT_WHEEL, RIGHT_WHEEL = 'left_wheel_link', 'right_wheel_link'
LEFT_JOINT, RIGHT_JOINT = 'left_wheel_joint', 'right_wheel_joint'
LIDAR_JOINT = 'lidar_joint'
CAMERA_LINK, CAMERA_JOINT = 'camera', 'camera_joint'
CASTER_LINK, CASTER_JOINT = 'caster_link', 'caster_joint'
CAMERA_GZ_LINK, CAMERA_GZ_JOINT = 'camera_gz', 'camera_joint_gz'
CHASSIS_MESH = 'mbot-classic-simplied.dae'   # in mbot_description/meshes
LIDAR_MATERIAL = 'ID69'              # the RPLidar A1 in CHASSIS_MESH

MODEL_PREFIX = '/model/mbot'
IMU_RATE, ODOMETRY_RATE, JOINT_STATE_RATE, CAMERA_RATE = 100, 200, 200, 10
CAMERA_WIDTH, CAMERA_HEIGHT = 640, 480
CAMERA_HFOV = 1.085                  # rad
CAMERA_NOISE_STD = 0.007

BODY_COLOR = '0.15 0.35 0.75 1'
BLACK = '0.05 0.05 0.05 1'           # wheels and lidar
LIDAR_COLOR = WHEEL_COLOR = BLACK
CASTER_COLOR = '0.6 0.6 0.6 1'
# mesh_simplify colors for CHASSIS_MESH: its CAD file draws the black lidar grey.
CHASSIS_COLORS = {LIDAR_MATERIAL: tuple(float(v) for v in BLACK.split())}


@dataclass(frozen=True)
class InjectOptions:
    seed: int = 0
    geometry_error: float = 0.01     # max relative error of true wheel radii and track
    visual: str = 'simple'           # simple | mesh
    camera: bool = False
    camera_hfov: float = CAMERA_HFOV
    chassis_mesh: str | None = None  # with visual mesh: path of a lighter chassis mesh

    def __post_init__(self):
        if self.visual not in ('simple', 'mesh'):
            raise ValueError(f"visual must be 'simple' or 'mesh', got {self.visual!r}")
        if not 0.0 <= self.geometry_error < 0.5:
            raise ValueError(f'geometry_error must be in [0, 0.5), got {self.geometry_error}')
        if not 0.0 < self.camera_hfov < math.pi:
            raise ValueError(f'camera_hfov must be in (0, pi), got {self.camera_hfov}')


@dataclass(frozen=True)
class TrueGeometry:
    left_wheel_radius: float
    right_wheel_radius: float
    base_radius: float


def true_geometry(seed: int, geometry_error: float) -> TrueGeometry:
    """Return true wheel radii and half track, each within ``geometry_error`` of nominal."""
    rng = random.Random(seed)

    def perturb(nominal: float) -> float:
        return nominal * (1.0 + rng.uniform(-geometry_error, geometry_error))

    return TrueGeometry(perturb(WHEEL_RADIUS), perturb(WHEEL_RADIUS), perturb(BASE_RADIUS))


def inject(urdf_xml: str, options: InjectOptions | Mapping | None = None, **overrides) -> str:
    """
    Return the Gazebo-ready URDF for the mbot_description URDF ``urdf_xml``.

    Options come as an ``InjectOptions``, a mapping, keyword arguments
    (``inject(xml, seed=1, camera=True)``) or a mix, keywords winning.
    """
    opts = _options(options, overrides)
    robot = ET.fromstring(urdf_xml)
    if robot.tag != 'robot':
        raise ValueError(f'expected a <robot> root element, got <{robot.tag}>')
    links = {link.get('name'): link for link in robot.findall('link')}
    joints = {joint.get('name'): joint for joint in robot.findall('joint')}
    _require(links, 'link', [BASE_FOOTPRINT, BASE_LINK, LEFT_WHEEL, RIGHT_WHEEL]
             + ([CAMERA_LINK] if opts.camera else []))
    _require(joints, 'joint', [LEFT_JOINT, RIGHT_JOINT] + ([CAMERA_JOINT] if opts.camera else []))
    for name in (CASTER_LINK, CAMERA_GZ_LINK, CASTER_JOINT, CAMERA_GZ_JOINT):
        if name in links or name in joints:
            raise ValueError(f'the URDF already has a link or joint named {name}')

    geometry = true_geometry(opts.seed, opts.geometry_error)
    robot.insert(0, ET.Comment(
        f' mbot_sim: seed {opts.seed}, true wheel radii {geometry.left_wheel_radius:.6f} (left) '
        f'{geometry.right_wheel_radius:.6f} (right), true base radius '
        f'{geometry.base_radius:.6f}, nominal {WHEEL_RADIUS} / {BASE_RADIUS} '))

    _setup_chassis(links[BASE_LINK], joints.get(LIDAR_JOINT), opts.visual, opts.chassis_mesh)
    _setup_wheel(links[LEFT_WHEEL], joints[LEFT_JOINT], geometry.left_wheel_radius,
                 geometry.base_radius)
    _setup_wheel(links[RIGHT_WHEEL], joints[RIGHT_JOINT], geometry.right_wheel_radius,
                 geometry.base_radius)
    robot.append(_caster_link())
    robot.append(_joint(CASTER_JOINT, 'fixed', BASE_LINK, CASTER_LINK, CASTER_XYZ))
    if opts.camera:
        # Same origin as the optical frame `camera`, body convention (x forward).
        camera_joint = joints[CAMERA_JOINT]
        camera_gz = ET.SubElement(robot, 'link', name=CAMERA_GZ_LINK)
        camera_gz.append(_inertial(CAMERA_GZ_MASS, (0, 0, 0),
                                   _sphere_inertia(CAMERA_GZ_MASS, 0.01)))
        robot.append(_joint(CAMERA_GZ_JOINT, 'fixed', camera_joint.find('parent').get('link'),
                            CAMERA_GZ_LINK, _xyz(camera_joint)))
    for link in robot.findall('link'):
        if link.find('inertial') is None and (link.find('visual') is not None
                                              or link.find('collision') is not None):
            link.insert(0, _inertial(DEFAULT_MASS, (0, 0, 0), _sphere_inertia(DEFAULT_MASS, 0.02)))

    robot.extend(_gazebo_blocks(opts))
    ET.indent(robot, space='  ')
    return '<?xml version="1.0"?>\n' + ET.tostring(robot, encoding='unicode') + '\n'


# ---------------------------------------------------------------- links


def _setup_chassis(link: ET.Element, lidar_joint: ET.Element | None, visual: str,
                   chassis_mesh: str | None = None) -> None:
    _remove_all(link, 'inertial', 'collision')
    link.insert(0, _inertial(CHASSIS_MASS, CHASSIS_XYZ, _box_inertia(CHASSIS_MASS, CHASSIS_SIZE)))
    link.append(_shape('collision', CHASSIS_XYZ, 'box', size=_fmt(*CHASSIS_SIZE)))
    if visual == 'simple':
        _remove_all(link, 'visual')
        link.append(_shape('visual', CHASSIS_XYZ, 'box', size=_fmt(*CHASSIS_SIZE),
                           color=('mbot_body', BODY_COLOR)))
        if lidar_joint is not None:
            lidar_z = _xyz(lidar_joint)[2] - LIDAR_VISUAL_LENGTH / 2.0
            link.append(_shape('visual', (0, 0, lidar_z), 'cylinder',
                               radius=_fmt(LIDAR_VISUAL_RADIUS),
                               length=_fmt(LIDAR_VISUAL_LENGTH),
                               color=('mbot_lidar', LIDAR_COLOR)))
    elif chassis_mesh:
        # mesh_simplify's copy has the original frame and materials, so only the file changes.
        for mesh in link.iter('mesh'):
            mesh.set('filename', f'file://{Path(chassis_mesh).absolute()}')


def _setup_wheel(link: ET.Element, joint: ET.Element, radius: float, base_radius: float) -> None:
    """
    Collision sphere centred on the joint, inertial, true track and limits.

    A sphere touches the ground in one point straight below the joint, so the
    effective track is exactly the joint spacing. A cylinder lying on the
    ground touches it along its width and the solver may push the contact to
    either rim, which changes the track by up to the wheel width (about 8 %
    less rotation per wheel turn in tests).
    """
    _remove_all(link, 'inertial', 'collision')
    link.insert(0, _inertial(WHEEL_MASS, (0, 0, 0), _cylinder_inertia(WHEEL_MASS, radius,
                                                                      WHEEL_WIDTH)))
    link.append(_shape('collision', (0, 0, 0), 'sphere', radius=_fmt(radius)))
    # mbot_description's "black" is 0.2 grey, which Gazebo's lights show light grey.
    for visual in link.findall('visual'):
        _remove_all(visual, 'material')
        ET.SubElement(ET.SubElement(visual, 'material', name='mbot_wheel'), 'color',
                      rgba=WHEEL_COLOR)

    x, y, z = _xyz(joint)
    if abs(y) < 1e-6:
        raise ValueError(f"joint {joint.get('name')} has no lateral offset to perturb")
    joint.find('origin').set('xyz', _fmt(x, math.copysign(base_radius, y), z))
    _remove_all(joint, 'limit', 'dynamics')
    ET.SubElement(joint, 'limit', effort=_fmt(WHEEL_EFFORT), velocity=_fmt(WHEEL_VELOCITY))
    ET.SubElement(joint, 'dynamics', damping=_fmt(WHEEL_DAMPING), friction='0')


def _caster_link() -> ET.Element:
    link = ET.Element('link', name=CASTER_LINK)
    link.append(_inertial(CASTER_MASS, (0, 0, 0), _sphere_inertia(CASTER_MASS, CASTER_RADIUS)))
    link.append(_shape('visual', (0, 0, 0), 'sphere', radius=_fmt(CASTER_RADIUS),
                       color=('mbot_caster', CASTER_COLOR)))
    link.append(_shape('collision', (0, 0, 0), 'sphere', radius=_fmt(CASTER_RADIUS)))
    return link


def _joint(name: str, kind: str, parent: str, child: str, xyz) -> ET.Element:
    joint = ET.Element('joint', name=name, type=kind)
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link=child)
    ET.SubElement(joint, 'origin', xyz=_fmt(*xyz), rpy='0 0 0')
    return joint


def _shape(kind: str, xyz, geometry: str, color: tuple[str, str] | None = None,
           **attributes: str) -> ET.Element:
    element = ET.Element(kind)
    ET.SubElement(element, 'origin', xyz=_fmt(*xyz), rpy='0 0 0')
    ET.SubElement(ET.SubElement(element, 'geometry'), geometry, **attributes)
    if color is not None:
        name, rgba = color
        ET.SubElement(ET.SubElement(element, 'material', name=name), 'color', rgba=rgba)
    return element


def _inertial(mass: float, xyz, diagonal: tuple[float, float, float]) -> ET.Element:
    inertial = ET.Element('inertial')
    ET.SubElement(inertial, 'origin', xyz=_fmt(*xyz), rpy='0 0 0')
    ET.SubElement(inertial, 'mass', value=_fmt(mass))
    ixx, iyy, izz = diagonal
    ET.SubElement(inertial, 'inertia', ixx=_sci(ixx), ixy='0', ixz='0', iyy=_sci(iyy),
                  iyz='0', izz=_sci(izz))
    return inertial


def _box_inertia(mass: float, size) -> tuple[float, float, float]:
    x, y, z = size
    return (mass * (y * y + z * z) / 12.0, mass * (x * x + z * z) / 12.0,
            mass * (x * x + y * y) / 12.0)


def _cylinder_inertia(mass: float, radius: float, length: float) -> tuple[float, float, float]:
    """About the cylinder's own z axis (the wheel axle)."""
    side = mass * (3.0 * radius * radius + length * length) / 12.0
    return side, side, mass * radius * radius / 2.0


def _sphere_inertia(mass: float, radius: float) -> tuple[float, float, float]:
    moment = 0.4 * mass * radius * radius
    return moment, moment, moment


# ---------------------------------------------------------------- Gazebo


def _gazebo_blocks(opts: InjectOptions) -> list[ET.Element]:
    blocks = []
    for link, mu in ((LEFT_WHEEL, WHEEL_MU), (RIGHT_WHEEL, WHEEL_MU), (CASTER_LINK, CASTER_MU)):
        block = _gazebo(link)
        _text(block, 'mu1', _fmt(mu))
        _text(block, 'mu2', _fmt(mu))
        blocks.append(block)

    # Fixed joints are lumped into the parent link when converted to SDF. Keep
    # the caster as its own link so its friction applies to it alone, and the
    # camera link so the sensor keeps the body-convention frame.
    preserved = [CASTER_JOINT] + ([CAMERA_GZ_JOINT] if opts.camera else [])
    for joint in preserved:
        _text(_gazebo(joint, blocks), 'preserveFixedJoint', 'true')

    # base_link is lumped into base_footprint: gz_frame_id keeps the frame id.
    imu = ET.SubElement(_gazebo(BASE_LINK, blocks), 'sensor', name='imu', type='imu')
    _text(imu, 'always_on', 'true')
    _text(imu, 'update_rate', str(IMU_RATE))
    _text(imu, 'topic', f'{MODEL_PREFIX}/imu')
    _text(imu, 'gz_frame_id', BASE_LINK)

    if opts.camera:
        blocks.append(_camera_block(opts.camera_hfov))

    systems = _gazebo(None, blocks)
    diff_drive = _plugin(systems, 'gz-sim-diff-drive-system', 'gz::sim::systems::DiffDrive')
    _text(diff_drive, 'left_joint', LEFT_JOINT)
    _text(diff_drive, 'right_joint', RIGHT_JOINT)
    _text(diff_drive, 'wheel_separation', _fmt(2.0 * BASE_RADIUS))
    _text(diff_drive, 'wheel_radius', _fmt(WHEEL_RADIUS))
    _text(diff_drive, 'topic', f'{MODEL_PREFIX}/cmd_vel')
    # Never bridged: only base_emulator publishes odom -> base_footprint.
    _text(diff_drive, 'odom_topic', f'{MODEL_PREFIX}/diff_drive/odometry')
    _text(diff_drive, 'tf_topic', f'{MODEL_PREFIX}/diff_drive/tf')
    _text(diff_drive, 'frame_id', 'odom')
    _text(diff_drive, 'child_frame_id', BASE_FOOTPRINT)

    joint_states = _plugin(systems, 'gz-sim-joint-state-publisher-system',
                           'gz::sim::systems::JointStatePublisher')
    _text(joint_states, 'joint_name', LEFT_JOINT)
    _text(joint_states, 'joint_name', RIGHT_JOINT)
    # Without a rate the system publishes every physics step (1 kHz).
    _text(joint_states, 'update_rate', str(JOINT_STATE_RATE))

    odometry = _plugin(systems, 'gz-sim-odometry-publisher-system',
                       'gz::sim::systems::OdometryPublisher')
    _text(odometry, 'odom_frame', 'odom')
    _text(odometry, 'robot_base_frame', BASE_FOOTPRINT)
    _text(odometry, 'odom_publish_frequency', str(ODOMETRY_RATE))
    _text(odometry, 'odom_topic', f'{MODEL_PREFIX}/odometry')
    _text(odometry, 'dimensions', '2')
    return blocks


def _camera_block(hfov: float) -> ET.Element:
    block = _gazebo(CAMERA_GZ_LINK)
    sensor = ET.SubElement(block, 'sensor', name='camera', type='camera')
    _text(sensor, 'always_on', 'true')
    _text(sensor, 'update_rate', str(CAMERA_RATE))
    _text(sensor, 'topic', '/camera/image_raw')
    _text(sensor, 'gz_frame_id', CAMERA_LINK)
    camera = ET.SubElement(sensor, 'camera', name='camera')
    _text(camera, 'camera_info_topic', '/camera/camera_info')
    _text(camera, 'horizontal_fov', _fmt(hfov))
    image = ET.SubElement(camera, 'image')
    _text(image, 'width', str(CAMERA_WIDTH))
    _text(image, 'height', str(CAMERA_HEIGHT))
    _text(image, 'format', 'R8G8B8')
    # No multisampling (default 4): in software rendering it multiplies the
    # cost of each frame, and the real camera's optics blur edges anyway.
    _text(image, 'anti_aliasing', '0')
    clip = ET.SubElement(camera, 'clip')
    _text(clip, 'near', '0.01')
    _text(clip, 'far', '10')
    noise = ET.SubElement(camera, 'noise')
    _text(noise, 'type', 'gaussian')
    _text(noise, 'mean', '0')
    _text(noise, 'stddev', _fmt(CAMERA_NOISE_STD))
    _text(camera, 'optical_frame_id', CAMERA_LINK)
    return block


def _gazebo(reference: str | None, blocks: list | None = None) -> ET.Element:
    block = ET.Element('gazebo')
    if reference is not None:
        block.set('reference', reference)
    if blocks is not None:
        blocks.append(block)
    return block


def _plugin(parent: ET.Element, filename: str, name: str) -> ET.Element:
    return ET.SubElement(parent, 'plugin', filename=filename, name=name)


# ---------------------------------------------------------------- helpers


def _options(options, overrides: Mapping) -> InjectOptions:
    if options is None:
        options = InjectOptions()
    elif isinstance(options, Mapping):
        options = InjectOptions(**_checked(options))
    elif not isinstance(options, InjectOptions):
        raise TypeError(
            f'options must be InjectOptions or a mapping, got {type(options).__name__}')
    return replace(options, **_checked(overrides)) if overrides else options


def _checked(values: Mapping) -> dict:
    unknown = set(values) - {f.name for f in fields(InjectOptions)}
    if unknown:
        raise TypeError(f"unknown inject option(s): {', '.join(sorted(unknown))}")
    return dict(values)


def _require(items: dict, kind: str, names: list[str]) -> None:
    missing = [n for n in names if n not in items]
    if missing:
        raise ValueError(f"the URDF has no {kind}(s) {', '.join(missing)}")


def _remove_all(element: ET.Element, *tags: str) -> None:
    for tag in tags:
        for child in element.findall(tag):
            element.remove(child)


def _xyz(joint: ET.Element) -> tuple[float, float, float]:
    origin = joint.find('origin')
    if origin is None:
        return 0.0, 0.0, 0.0
    return tuple(float(v) for v in origin.get('xyz', '0 0 0').split())


def _text(parent: ET.Element, tag: str, text: str) -> ET.Element:
    element = ET.SubElement(parent, tag)
    element.text = text
    return element


def _fmt(*values: float) -> str:
    return ' '.join(f'{float(v) + 0.0:.6f}'.rstrip('0').rstrip('.') for v in values)


def _sci(value: float) -> str:
    return f'{value:.6e}'


# ---------------------------------------------------------------- CLI


def default_xacro_path() -> Path:
    """mbot_classic.urdf.xacro of the installed mbot_description package."""
    from ament_index_python.packages import get_package_share_directory
    share = Path(get_package_share_directory('mbot_description'))
    return share / 'urdf' / 'mbot_classic.urdf.xacro'


def xacro_to_urdf(path: str | Path) -> str:
    """Run xacro on ``path`` and return the URDF string."""
    import xacro
    return xacro.process_file(str(path)).toxml()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog='make_sim_urdf',
        description='Make the Gazebo-ready MBot URDF from mbot_description.')
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('urdf', nargs='?', help="input URDF file ('-' for stdin)")
    source.add_argument('--xacro', nargs='?', const='', metavar='XACRO',
                        help='run xacro on this file (default: mbot_description '
                             'urdf/mbot_classic.urdf.xacro)')
    parser.add_argument('-o', '--output', help='output file (default: stdout)')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--geometry-error', type=float, default=0.01,
                        help='max relative error of the true wheel radii and track')
    parser.add_argument('--visual', choices=('simple', 'mesh'), default='simple')
    parser.add_argument('--camera', action='store_true', help='add the camera sensor')
    parser.add_argument('--camera-hfov', type=float, default=CAMERA_HFOV, metavar='RAD')
    args = parser.parse_args(argv)

    try:
        if args.xacro is not None:
            urdf_xml = xacro_to_urdf(args.xacro or default_xacro_path())
        elif args.urdf == '-':
            urdf_xml = sys.stdin.read()
        else:
            urdf_xml = Path(args.urdf).read_text()
        result = inject(urdf_xml, InjectOptions(
            seed=args.seed, geometry_error=args.geometry_error, visual=args.visual,
            camera=args.camera, camera_hfov=args.camera_hfov))
    except (ValueError, OSError, ET.ParseError) as err:
        print(f'make_sim_urdf: error: {err}', file=sys.stderr)
        return 1
    if args.output:
        Path(args.output).write_text(result)
    else:
        sys.stdout.write(result)
    return 0


if __name__ == '__main__':
    sys.exit(main())
