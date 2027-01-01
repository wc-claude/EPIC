"""Run an EPIC exploration in the built-in simulator.

    ros2 launch epic_planner factory.launch.py      (or cave / garage)

Arguments (add name:=value to the command):
    map       garage, cave or factory: which settings and start position to use
    map_file  path of the .pcd map; default MARSIM/map_generator/resource/<map>.pcd
    use_gpu   auto, true or false: simulate the LiDAR with OpenGL or on the CPU;
              auto tries OpenGL first
    rviz      true or false: open RViz
"""
import os
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ODOM = '/quad_0/lidar_slam/odom'

# Where the drone starts, and how far the simulated LiDAR sees (metres).
MAPS = {
    'garage': {'start': (5.0, 0.0, 2.0), 'sensing_horizon': 60.0},
    'cave': {'start': (5.0, 0.0, 2.0), 'sensing_horizon': 60.0},
    'factory': {'start': (5.0, 0.0, 3.0), 'sensing_horizon': 40.0},
}


def find_map(name, map_file):
    if map_file:
        path = os.path.abspath(os.path.expanduser(map_file))
    else:
        with open(os.path.join(get_package_share_directory('map_generator'), 'map_dir')) as f:
            path = os.path.join(f.read().strip(), name + '.pcd')
    if not os.path.isfile(path):
        raise RuntimeError(
            f'Map file not found: {path}\n'
            'Download the maps (see the README) and put them there, '
            'or give another path with map_file:=/path/to/map.pcd')
    return path


def choose_gpu(use_gpu):
    """Return (use the OpenGL renderer?, message for the log)."""
    renderer = os.path.join(
        get_package_prefix('local_sensing_node'), 'lib', 'local_sensing_node',
        'opengl_render_node')
    built = os.path.isfile(renderer)
    use_gpu = use_gpu.lower()
    if use_gpu == 'true':
        if not built:
            raise RuntimeError(
                'use_gpu:=true, but the GPU renderer was not built because GLFW is missing. '
                'Install it (sudo apt install libglfw3-dev), run colcon build again, '
                'or use use_gpu:=false.')
        return True, 'LiDAR renderer: GPU (OpenGL)'
    if use_gpu == 'false':
        return False, 'LiDAR renderer: CPU'
    if use_gpu != 'auto':
        raise RuntimeError(f'use_gpu must be auto, true or false, not "{use_gpu}"')
    if not built:
        return False, 'LiDAR renderer: CPU (the GPU renderer was not built: no GLFW)'
    if not os.environ.get('DISPLAY'):
        return False, 'LiDAR renderer: CPU (the GPU renderer needs a display, and $DISPLAY is not set)'
    try:
        check = subprocess.run([renderer, '--check'], capture_output=True, text=True, timeout=20)
        lines = check.stdout.strip().splitlines() or ['it crashed']
        ok, detail = check.returncode == 0, lines[-1]
    except subprocess.TimeoutExpired:
        ok, detail = False, 'it did not respond'
    if ok:
        return True, f'LiDAR renderer: GPU ({detail})'
    return False, f'LiDAR renderer: CPU (OpenGL does not work here: {detail})'


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    name = arg('map')
    if name not in MAPS:
        raise RuntimeError(f'Unknown map "{name}"; choose one of: {", ".join(MAPS)}')
    world = MAPS[name]
    x, y, z = world['start']
    start = {'init_state_x': x, 'init_state_y': y, 'init_state_z': z}
    map_file = find_map(name, arg('map_file'))
    use_gpu, gpu_message = choose_gpu(arg('use_gpu'))

    # The travelling-salesman solver exchanges files with the planner.
    tsp_dir = os.path.join(
        os.environ.get('ROS_HOME', os.path.expanduser('~/.ros')), 'epic_tsp')
    os.makedirs(tsp_dir, exist_ok=True)

    actions = [
        LogInfo(msg='Map: ' + map_file),
        LogInfo(msg=gpu_message),

        # ---- planner ----
        Node(
            package='epic_planner', executable='exploration_node', name='exploration_node',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('epic_planner'), 'config',
                             name + '.yaml'),
                {
                    'fsm.thresh_replan': 0.5,
                    'fsm.emergency_replan_control_error': 1.5,
                    'fsm.replan_time': 0.2,
                    'fsm.debug_planner': False,
                    'exploration.tsp_dir': tsp_dir,
                    'bubble_astar.allocate_num': 1000000,
                    'bubble_astar.lambda_heu': 100.0,
                    'bubble_astar.debug': False,
                    'bubble_astar.resolution_astar': 0.2,
                    'bubble_topo.cube_discrete_size': 0.3,
                },
            ]),
        Node(
            package='plan_manage', executable='traj_server', name='traj_server',
            output='screen',
            remappings=[('/position_cmd', '/planning/pos_cmd')]),
        Node(
            package='waypoint_generator', executable='waypoint_generator',
            name='waypoint_generator', output='screen',
            parameters=[{'waypoint_type': 'point'}],
            remappings=[('~/odom', ODOM),
                        ('~/goal', '/move_base_simple/goal'),
                        ('~/traj_start_trigger', '/traj_start_trigger')]),

        # ---- simulator ----
        Node(
            package='mars_drone_sim', executable='quadrotor_dynamics_node',
            name='quad0_quadrotor_dynamics',
            parameters=[{'mass': 1.9, 'simulation_rate': 200.0, 'quadrotor_name': 'quad_0',
                         **start}],
            remappings=[('~/odom', ODOM),
                        ('~/cmd_RPM', '/quad_0/cmdRPM'),
                        ('~/imu', '/quad_0/imu')]),
        Node(
            package='cascade_pid', executable='cascade_pid_node', name='quad0_cascadePID_node',
            parameters=[{'drone_id': 0, 'controller_rate': 200.0, 'quadrotor_name': 'quad_0',
                         'init_state_yaw': 0.0, 'angle_stable_time': 0.1, 'damping_ratio': 1.1,
                         **start}],
            remappings=[('~/odom', ODOM),
                        ('~/cmd_RPM', '/quad_0/cmdRPM'),
                        ('~/cmd_pose', '/quad_0/pos_cmd'),
                        ('~/position_cmd', '/planning/pos_cmd')]),
        Node(
            package='map_generator', executable='map_pub', name='map_pub', output='screen',
            arguments=[map_file],
            # The CPU renderer builds its world from this cloud, at the
            # resolution given to the renderer below.
            parameters=[{'downsample_res': 0.05 if use_gpu else 0.1}]),
        Node(
            package='local_sensing_node',
            executable='opengl_render_node' if use_gpu else 'pcl_render_node',
            name='quad0_pcl_render_node', output='screen',
            arguments=[map_file] if use_gpu else [],
            # A Livox Mid-360 tilted by 40 degrees. The planner configuration
            # assumes the same mounting (lidar_perception.*).
            parameters=[{
                'drone_id': 0,
                'uav_num': 1,
                'quadrotor_name': 'quad_0',
                'lidar_pitch': 40.0,
                'is_360lidar': 1,
                'sensing_horizon': world['sensing_horizon'],
                'sensing_rate': 10.0,
                'estimation_rate': 10.0,
                'polar_resolution': 0.2,
                'yaw_fov': 360.0,
                'vertical_fov': 90.0,
                'min_raylength': 1.0,
                'livox_linestep': 1.4,
                'curvature_limit': 100.0,
                'hash_cubesize': 5.0,
                'use_avia_pattern': 0,
                'use_vlp32_pattern': 0,
                'use_minicf_pattern': 1,
                'use_os128_pattern': 0,
                'downsample_res': 0.1,
                'dynobj_enable': 0,
                'dynobject_size': 0.8,
                'dynobject_num': 10,
                'dyn_mode': 2,
                'dyn_velocity': 1.0,
                'use_uav_extra_model': 0,
                'collisioncheck_enable': 0,
                'collision_range': 0.3,
                'output_pcd': 0,
            }],
            remappings=[('~/global_map', '/map_generator/global_cloud'),
                        ('~/odometry', ODOM)],
            # Without LiDAR data the planner would wait for ever.
            on_exit=Shutdown(reason='the LiDAR renderer stopped')),

        # ---- display ----
        Node(
            package='odom_visualization', executable='odom_visualization',
            name='quad0_odom_visualization', output='screen',
            parameters=[{
                'init_x': 0.0, 'init_y': 0.0, 'init_z': 1.0,
                'color.r': 0.0, 'color.g': 1.0, 'color.b': 1.0, 'color.a': 1.0,
                'covariance_scale': 100.0,
                'robot_scale': 1.0,
                'quadrotor_name': 'quad0',
                'drone_id': 0,
                'mesh_resource': 'package://odom_visualization/meshes/yunque.dae',
            }],
            remappings=[('~/odom', ODOM)]),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='world_to_navigation',
            arguments=['--frame-id', 'world', '--child-frame-id', 'navigation']),
    ]
    if arg('rviz').lower() in ('true', '1', 'yes'):
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2', output='log',
            arguments=['-d', os.path.join(get_package_share_directory('plan_manage'),
                                          'config', 'traj.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='factory',
                              description='garage, cave or factory'),
        DeclareLaunchArgument('map_file', default_value='',
                              description='path of the .pcd map (default: the map of that name in '
                                          'MARSIM/map_generator/resource)'),
        DeclareLaunchArgument('use_gpu', default_value='auto',
                              description='auto, true or false: render the LiDAR with OpenGL'),
        DeclareLaunchArgument('rviz', default_value='true', description='open RViz'),
        OpaqueFunction(function=setup),
    ])
