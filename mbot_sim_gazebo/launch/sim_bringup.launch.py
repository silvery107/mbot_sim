#!/usr/bin/env python3
"""
Simulated MBot bringup: the one command students run instead of mbot_bringup.

    ros2 launch mbot_sim_gazebo sim_bringup.launch.py world:=maze1

Builds the world from a layout, starts a headless Gazebo server, spawns the
injected robot URDF, bridges the sim-internal topics and starts the nodes that
replace the robot drivers (DESIGN.md sections 3 and 9).
"""

import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.conditions import evaluate_condition_expression
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node

OUTPUT_ROOT = '/tmp/mbot_sim'
ROBOT_NAME = 'mbot'
GUI_HINT = ('this shell has no display (the sim container never has one). From a host '
            'terminal in mbot_sim/docker run "docker compose --profile gui run --rm gui" for '
            'the Gazebo window, or append "rviz2 -d /opt/mbot_ws/install/share/mbot_sim_gazebo/'
            'rviz/sim.rviz" for RViz. The sim itself keeps running.')


def _has_display():
    """Whether GUI programs started here can reach an X server."""
    display = os.environ.get('DISPLAY', '')
    if not display:
        return False
    if display.startswith(':'):
        # A local display needs its X socket inside this container.
        number = display[1:].split('.')[0]
        return os.path.exists(f'/tmp/.X11-unix/X{number}')
    return True


def _render_bridge_config(template_path, out_path, world_name, camera):
    """Fill the world name into the bridge template and drop camera entries if unused."""
    with open(template_path) as f:
        entries = yaml.safe_load(f)
    rendered = []
    for entry in entries:
        if entry.pop('camera_only', False) and not camera:
            continue
        rendered.append({
            key: value.replace('@WORLD@', world_name) if isinstance(value, str) else value
            for key, value in entry.items()
        })
    with open(out_path, 'w') as f:
        yaml.safe_dump(rendered, f, sort_keys=False)
    return out_path


RVIZ_CONFIGS = {'sim': 'sim.rviz', 'camera': 'sim_camera.rviz',
                'camera_map': 'sim_camera_map.rviz', 'navigation': 'sim_navigation.rviz'}


def _window_actions(sim_share, out_dir, world, gui, rviz, rviz_config, camera):
    """Gazebo GUI on the left half of the primary monitor, RViz on the right half."""
    from mbot_sim_gazebo import gui_layout

    left, right = gui_layout.split_monitor(gui_layout.monitor_area())
    bounds = gui_layout.wall_bounds(world['ground_truth_yaml'])
    actions = []
    if gui:
        gui_config = gui_layout.write_gazebo_gui_config(
            os.path.join(sim_share, 'config', 'gui.config.in'),
            os.path.join(out_dir, 'gui.config'), left, gui_layout.gazebo_camera_pose(bounds))
        actions.append(ExecuteProcess(
            name='gz_gui', cmd=['gz', 'sim', '-g', '--gui-config', gui_config], output='screen'))
    if rviz:
        name = rviz_config or ('camera' if camera else 'sim')
        source = (name if name.endswith('.rviz')
                  else os.path.join(sim_share, 'rviz', RVIZ_CONFIGS[name]))
        # odom, and the map frame of slam_toolbox, start at the spawn pose. A map
        # frame can also be the world frame (the ground-truth map), so map-frame
        # layouts are fitted to both.
        spawn = world['spawn']
        in_spawn = gui_layout.bounds_in_frame(
            bounds, (float(spawn['x']), float(spawn['y']), float(spawn['yaw'])))

        def write(path, out):
            view = (gui_layout.union_bounds(in_spawn, bounds)
                    if gui_layout.fixed_frame(path) == 'map' else in_spawn)
            return gui_layout.write_rviz_config(path, out, right, view)

        # Write every layout next to the world files, so RViz can switch to another
        # one (File > Open Config) without a restart, e.g. from odom to map frame.
        for other in RVIZ_CONFIGS.values():
            write(os.path.join(sim_share, 'rviz', other), os.path.join(out_dir, other))
        config = write(source, os.path.join(out_dir, os.path.basename(source)))
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', config]))
    return actions


def _launch_setup(context):
    from mbot_sim_gazebo.layout import load_layout, resolve_layout
    from mbot_sim_gazebo.mesh_simplify import ensure_simplified
    from mbot_sim_gazebo.urdf_injector import CHASSIS_MESH, inject
    from mbot_sim_gazebo.world_builder import build

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def flag(name):
        return evaluate_condition_expression(context, [LaunchConfiguration(name)])

    seed = int(arg('seed'))
    camera = flag('camera')
    gui = flag('gui')
    distortion = flag('distortion')
    rviz = flag('rviz')
    shadows = flag('shadows')
    geometry_error = float(arg('geometry_error'))
    visual = arg('visual')
    if visual == 'auto':
        visual = 'mesh' if gui else 'simple'
    rviz_config = arg('rviz_config')
    if rviz_config and not rviz_config.endswith('.rviz') and rviz_config not in RVIZ_CONFIGS:
        raise ValueError(f"rviz_config '{rviz_config}': use one of "
                         f"{', '.join(RVIZ_CONFIGS)} or a path to an .rviz file")

    sim_share = get_package_share_directory('mbot_sim_gazebo')
    description_share = get_package_share_directory('mbot_description')

    layout_path = str(resolve_layout(arg('world')))
    world_name = load_layout(layout_path).name
    out_dir = os.path.join(OUTPUT_ROOT, world_name)

    world = build(layout_path, out_dir, camera=camera, shadows=shadows)
    spawn = world['spawn']
    spawn_x, spawn_y, spawn_yaw = (float(spawn[k]) for k in ('x', 'y', 'yaw'))

    # robot_state_publisher gets the original description, exactly as mbot_bringup.
    xacro_file = os.path.join(description_share, 'urdf', 'mbot_classic.urdf.xacro')
    robot_desc = xacro.process_file(xacro_file).toxml()

    # The Gazebo window draws a lighter copy of the chassis (mesh_simplify).
    chassis_mesh = None
    if visual == 'mesh':
        chassis_mesh = str(ensure_simplified(
            os.path.join(description_share, 'meshes', CHASSIS_MESH),
            os.path.join(out_dir, 'meshes', CHASSIS_MESH)))

    sim_urdf_path = os.path.join(out_dir, f'{ROBOT_NAME}.urdf')
    with open(sim_urdf_path, 'w') as f:
        f.write(inject(robot_desc, seed=seed, geometry_error=geometry_error,
                       camera=camera, visual=visual, chassis_mesh=chassis_mesh))

    bridge_config = _render_bridge_config(
        os.path.join(sim_share, 'config', 'bridge.yaml.in'),
        os.path.join(out_dir, 'bridge.yaml'), world_name, camera)
    emulator_params = os.path.join(sim_share, 'config', 'emulators.yaml')
    spawn_params = {'spawn_x': spawn_x, 'spawn_y': spawn_y, 'spawn_yaw': spawn_yaw}

    skipped = [name for name, wanted in (('gui', gui), ('rviz', rviz)) if wanted]
    if skipped and not _has_display():
        gui = rviz = False
    else:
        skipped = []

    server_cmd = ['gz', 'sim', '-s', '-r', world['world_sdf']]
    if camera and not gui:
        server_cmd.append('--headless-rendering')

    actions = [
        LogInfo(msg=f"mbot_sim: world '{world_name}' from {layout_path}, seed {seed}, "
                    f'camera {camera}, files in {out_dir}'),
        ExecuteProcess(
            name='gz_server', cmd=server_cmd, output='screen',
            on_exit=Shutdown(reason='gz sim server exited')),
        Node(
            package='ros_gz_sim', executable='create', name='spawn_mbot', output='screen',
            arguments=['-name', ROBOT_NAME, '-file', sim_urdf_path,
                       '-x', str(spawn_x), '-y', str(spawn_y), '-Y', str(spawn_yaw)]),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='ros_gz_bridge',
            output='screen',
            parameters=[{
                'config_file': bridge_config,
                'override_timestamps_with_wall_time': True,
            }]),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', output='screen',
            parameters=[{'use_sim_time': False, 'robot_description': robot_desc}]),
        Node(
            package='joint_state_publisher', executable='joint_state_publisher',
            name='joint_state_publisher', output='screen',
            parameters=[{'use_sim_time': False}]),
        Node(
            package='mbot_sim_emulators', executable='base_emulator',
            name='mbot_control_node', output='screen',
            parameters=[emulator_params, {'seed': seed, **spawn_params}]),
        Node(
            package='mbot_sim_emulators', executable='lidar_emulator',
            name='sllidar_node', output='screen',
            parameters=[emulator_params, {
                'seed': seed,
                'distortion': distortion,
                'map_yaml': world['ground_truth_yaml'],
                **spawn_params,
            }]),
    ]
    if skipped:
        actions.append(LogInfo(msg=f"WARNING: {' and '.join(f'{n}:=true' for n in skipped)} "
                                   f'skipped: {GUI_HINT}'))
    if camera:
        actions.append(Node(
            package='mbot_sim_emulators', executable='camera_relay', name='camera',
            output='screen'))
    if gui or rviz:
        actions += _window_actions(sim_share, out_dir, world, gui, rviz, rviz_config, camera)
    return actions


def generate_launch_description():
    sim_share = get_package_share_directory('mbot_sim_gazebo')
    description_share = get_package_share_directory('mbot_description')
    # package://mbot_description/... resolves against the parent of the share directory.
    resource_dirs = dict.fromkeys([
        os.path.dirname(description_share),
        os.path.dirname(sim_share),
        sim_share,
    ])

    arguments = [
        DeclareLaunchArgument(
            'world', default_value='maze1',
            description='Layout name in share/mbot_sim_gazebo/layouts or a path to a layout YAML'),
        DeclareLaunchArgument('seed', default_value='0', description='Random seed for all noise'),
        DeclareLaunchArgument(
            'camera', default_value='false', description='Add the camera sensor and bridge'),
        DeclareLaunchArgument('gui', default_value='false', description='Start the Gazebo GUI'),
        DeclareLaunchArgument(
            'distortion', default_value='true',
            description='Motion distortion of lidar scans (beams measured over the sweep)'),
        DeclareLaunchArgument(
            'visual', default_value='auto', choices=['auto', 'simple', 'mesh'],
            description='Robot visuals in Gazebo: mesh is the real chassis, simple a box '
                        '(lighter), auto uses mesh only with gui:=true'),
        DeclareLaunchArgument(
            'geometry_error', default_value='0.01',
            description='Max relative error of the true wheel radii and track'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz'),
        DeclareLaunchArgument(
            'shadows', default_value='false',
            description='Let the sun cast shadows (costs a lot in software rendering)'),
        DeclareLaunchArgument(
            'rviz_config', default_value='',
            description='RViz layout: sim (robot and scan in odom), camera (adds the map, '
                        'AMCL particles, Nav2 plan and the camera image), camera_map (the '
                        'same in the map frame), navigation (map frame, no camera) or a '
                        'path to an .rviz file. Default: camera in camera worlds, else sim'),
    ]

    environment = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', d) for d in resource_dirs
    ]
    # Keep gz-transport on the loopback interface unless the user chose otherwise.
    environment.append(SetEnvironmentVariable(
        'GZ_IP', EnvironmentVariable('GZ_IP', default_value='127.0.0.1')))

    return LaunchDescription(arguments + environment + [OpaqueFunction(function=_launch_setup)])
