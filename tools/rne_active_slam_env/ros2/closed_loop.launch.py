r"""Closed-loop autonomous exploration over ROS 2 in the active SLAM simulator.

Starts, with simulated time:

- ``sim_bridge.py``: the simulated robot (Mid-360 cloud and IMU, /clock, /bumper; /cmd_vel in)
  and the run's metrics; the launch ends when it exits;
- RKO-LIO's online node and graph_based_slam, with the harness's parameter files
  (eval_config.yaml: the walking preset plus the translation-only blend, the walking backend,
  the loop degeneracy gate);
  With ``store:=DIR``, lidarslam_lifelong runs instead of the two and adds the run to that store;
- lidarslam_active's exploration node (frontier_info, inflation 0.8 m as in the harness);
- the navigator (``navigator:=``): ``follower`` (default), ``path_follower.py``, pure pursuit on
  the explorer's path; or ``nav2``, Nav2's controller, planner, behaviour and BT navigator servers
  (``nav2_params.yaml``) driving to the explorer's ``/goal_pose``.

graph_based_slam broadcasts map -> odom (``publish_map_to_odom_tf``); lidarslam_active plans in
odom, where its coverage grid stays consistent.

ros2 here may run on another Python than rclpy's, so start it with the ROS one, e.g.::

  python3.12 /opt/ros/jazzy/bin/ros2 launch \\
      tools/rne_active_slam_env/ros2/closed_loop.launch.py out_dir:=/tmp/run
"""

import copy
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
PYTHON = '/usr/bin/python3.12'
RKO_PARAM = os.path.join(ROOT, 'tools', 'rne_active_slam_env',
                         'rko_lio_mid360_walking_translation_prior.yaml')
GRAPH_PARAM = os.path.join(ROOT, 'ros', 'lidarslam', 'param', 'lidarslam_mid360_rko_graph_walking.yaml')
LONG_RUNNING_PARAM = os.path.join(ROOT, 'ros', 'lidarslam', 'param', 'lidarslam_long_running.yaml')
LIFELONG_PARAM = os.path.join(ROOT, 'ros', 'lidarslam_lifelong', 'config', 'lifelong.yaml')
NAV2_PARAM = os.path.join(HERE, 'nav2_params.yaml')
LEVEL_SCAN = '/level_scan'
EXPLORATION_PARAM = os.path.join(ROOT, 'ros', 'lidarslam_active', 'config', 'exploration.yaml')
# The explorer among people, and with a navigation that may miss a goal.
PERSISTENT = {'scan_votes': True, 'keyframe_period': 2.0, 'goal_resend_timeout': 3.0,
              'rejected_retries': 1}


def odometry_params(out_dir, context):
    """Return the odometry's parameter file, with inertial_window if the launch asks for it."""
    if LaunchConfiguration('inertial_window').perform(context) != 'true':
        return RKO_PARAM
    path = os.path.join(out_dir, 'odometry_params.yaml')
    with open(RKO_PARAM, encoding='utf-8') as source, open(path, 'w', encoding='utf-8') as out:
        out.write(source.read() + '\ninertial_window: true\n')
    return path


def stored_map_parameters(out_dir):
    """Write nav2_params.yaml with the planner on lidarslam_lifelong's /map, in its frame."""
    with open(NAV2_PARAM, encoding='utf-8') as stream:
        nav2 = yaml.safe_load(stream)
    nav2['bt_navigator']['ros__parameters']['global_frame'] = 'map'
    nav2['behavior_server']['ros__parameters']['global_frame'] = 'map'
    # 20 ms aborted a goal when the computer was busy.
    nav2['bt_navigator']['ros__parameters']['default_server_timeout'] = 200
    costmap = nav2['global_costmap']['global_costmap']['ros__parameters']
    costmap['global_frame'] = 'map'
    costmap['initial_transform_timeout'] = 600.0  # map -> odom comes once the robot is localized
    costmap['static_layer']['map_topic'] = '/map'
    # The planner also has to see what the stored map does not hold yet: with /map alone it kept
    # planning through a crate put down since the last session, and the robot stood against it.
    # The level scan's heights are relative to the sensor: the map's floor is not at one height.
    local = nav2['local_costmap']['local_costmap']['ros__parameters']
    costmap['obstacle_layer'] = copy.deepcopy(local['obstacle_layer'])
    costmap['obstacle_layer']['cloud'].update(topic=LEVEL_SCAN, sensor_frame='livox_frame')
    costmap['plugins'] = ['static_layer', 'obstacle_layer', 'inflation_layer']
    path = os.path.join(out_dir, 'nav2_params.yaml')
    with open(path, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(nav2, stream)
    return path


def slower_tree(parameters, out_dir, loop_ms):
    """Write the parameter file with another period of the BT navigator's loop."""
    with open(parameters, encoding='utf-8') as stream:
        nav2 = yaml.safe_load(stream)
    nav2['bt_navigator']['ros__parameters']['bt_loop_duration'] = loop_ms
    path = os.path.join(out_dir, 'nav2_params.yaml')
    with open(path, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(nav2, stream)
    return path


def navigation_nodes(parameters, bridge, composed):
    """Return Nav2's servers for a parameter file and their lifecycle manager."""
    # What they command goes through the collision monitor to the robot.
    remap = [('cmd_vel', 'cmd_vel_nav')]
    servers = [('nav2_controller', 'controller_server',
                'nav2_controller::ControllerServer', remap),
               ('nav2_planner', 'planner_server', 'nav2_planner::PlannerServer', remap),
               ('nav2_behaviors', 'behavior_server', 'behavior_server::BehaviorServer', remap),
               ('nav2_bt_navigator', 'bt_navigator', 'nav2_bt_navigator::BtNavigator', remap),
               ('nav2_collision_monitor', 'collision_monitor',
                'nav2_collision_monitor::CollisionMonitor', [])]
    if composed:
        # All in one process. It gets the parameters too: the costmaps read them from there.
        nodes = [Node(package='rclcpp_components', executable='component_container_isolated',
                      name='nav2_container', parameters=[parameters], output='log'),
                 LoadComposableNodes(
                     target_container='nav2_container', composable_node_descriptions=[
                         ComposableNode(package=package, plugin=plugin, name=name,
                                        parameters=[parameters], remappings=remappings)
                         for package, name, plugin, remappings in servers])]
    else:
        nodes = [Node(package=package, executable=name, name=name, parameters=[parameters],
                      remappings=remappings, output='log')
                 for package, name, _, remappings in servers]
    # After the bridge's first frame, and so its first /clock: a costmap that starts waiting for its
    # transform at time 0 times out when the clock jumps to the simulated stamps, and Nav2 aborts
    # its bringup. The bridge logs its first frame as "t=0s"; a fixed delay was too short once.
    manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                   name='lifecycle_manager_navigation', parameters=[parameters], output='log')
    if composed:
        manager = LoadComposableNodes(
            target_container='nav2_container', composable_node_descriptions=[
                ComposableNode(package='nav2_lifecycle_manager',
                               plugin='nav2_lifecycle_manager::LifecycleManager',
                               name='lifecycle_manager_navigation', parameters=[parameters])])
    started = []

    def on_output(event):
        if not started and b' t=0s ' in event.text:
            started.append(True)
            return TimerAction(period=1.0, actions=[manager])
        return None

    nodes.append(RegisterEventHandler(OnProcessIO(
        target_action=bridge, on_stdout=on_output, on_stderr=on_output)))
    return nodes


def nodes(context):
    """Return the nodes, with the launch arguments resolved."""
    out_dir = LaunchConfiguration('out_dir').perform(context)
    save_dir = os.path.join(out_dir, 'map')
    os.makedirs(save_dir, exist_ok=True)
    with open(RKO_PARAM, encoding='utf-8') as stream:
        rko = yaml.safe_load(stream)
    rko.update({
        'lidar_topic': '/livox/lidar', 'imu_topic': '/livox/imu', 'base_frame': 'livox_frame',
        'odom_frame': 'odom', 'imu_acceleration_unit': 'auto', 'use_sim_time': True,
        'publish_deskewed_scan': True, 'odom_topic': '/rko_lio/odometry',
        'deskewed_scan_topic': '/rko_lio/frame',
    })
    graph_overrides = {
        'use_sim_time': True, 'use_odom_input': True, 'global_frame_id': 'map',
        'map_save_dir': save_dir,
        'save_pose_graph_path': os.path.join(save_dir, 'pose_graph.g2o'),
        'save_map_path': os.path.join(save_dir, 'map.pcd'),
        'extrinsic_lidar2base_quat_xyzw_xyz':
            [float(v) for v in rko['extrinsic_lidar2base_quat_xyzw_xyz']],
        # eval_config.yaml: the loop degeneracy gate (roadmap "False loop edges in the tunnels")
        'loop_min_translation_information_ratio': 0.002,
        'publish_map_to_odom_tf': True,
    }
    graph_parameters = [GRAPH_PARAM, graph_overrides]
    if LaunchConfiguration('long_running').perform(context).lower() == 'true':
        graph_parameters = [GRAPH_PARAM, LONG_RUNNING_PARAM, graph_overrides]
    navigator = LaunchConfiguration('navigator').perform(context)
    if navigator not in ('follower', 'nav2'):
        raise RuntimeError(f"navigator must be 'follower' or 'nav2', not {navigator!r}")
    bridge = ExecuteProcess(
        cmd=[PYTHON, os.path.join(HERE, 'sim_bridge.py'), '--ros-args',
             '-p', ['world:=', LaunchConfiguration('world')],
             '-p', ['seed:=', LaunchConfiguration('seed')],
             '-p', ['start:=', LaunchConfiguration('robot_start')],
             '-p', ['map_start:=', LaunchConfiguration('map_start')],
             '-p', ['crates:=', LaunchConfiguration('crates')],
             '-p', ['people:=', LaunchConfiguration('people')],
             '-p', ['person_beside:=', LaunchConfiguration('person_beside')],
             '-p', ['pilaster_spacing:=', LaunchConfiguration('pilaster_spacing')],
             '-p', ['max_seconds:=', LaunchConfiguration('max_seconds')],
             '-p', ['real_time_factor:=', LaunchConfiguration('real_time_factor')],
             '-p', f'out_dir:={out_dir}', '-p', f'save_dir:={save_dir}'],
        output='screen')
    slam = [
        Node(package='rko_lio', executable='online_node', name='rko_lio', parameters=[rko],
             output='log'),
        Node(package='graph_based_slam', executable='graph_based_slam_node',
             parameters=graph_parameters,
             remappings=[('odom_input', '/rko_lio/odometry'), ('cloud_input', '/rko_lio/frame')],
             output='log')]
    store = LaunchConfiguration('store').perform(context)
    if store:
        extra = os.path.join(out_dir, 'backend_overrides.yaml')
        with open(extra, 'w', encoding='utf-8') as stream:
            yaml.safe_dump({'/**': {'ros__parameters': {
                'loop_min_translation_information_ratio':
                    graph_overrides['loop_min_translation_information_ratio']}}}, stream)
        slam = [Node(
            package='lidarslam_lifelong', executable='lifelong_node', name='lidarslam_lifelong',
            output='screen', sigterm_timeout='600', sigkill_timeout='30',
            additional_env={'MALLOC_ARENA_MAX': LaunchConfiguration('malloc_arenas')},
            parameters=[LIFELONG_PARAM, {
                'drop_covered': LaunchConfiguration('drop_covered').perform(context) == 'true',
                'drop_stored': LaunchConfiguration('drop_stored').perform(context) == 'true',
                'drop_moving':
                    LaunchConfiguration('drop_moving').perform(context) == 'true',
                'ignore_walking':
                    LaunchConfiguration('ignore_walking').perform(context) == 'true',
                'odometry_threads':
                    int(LaunchConfiguration('odometry_threads').perform(context)),
                'events_executor':
                    LaunchConfiguration('events_executor').perform(context) == 'true',
                'compact_windows':
                    LaunchConfiguration('compact_windows').perform(context) == 'true',
                'window_sessions':
                    int(LaunchConfiguration('window_sessions').perform(context)),
                'detect_changes':
                    LaunchConfiguration('detect_changes').perform(context) == 'true',
                'use_sim_time': True, 'store': store, 'out_dir': os.path.join(out_dir, 'session'),
                'odometry_params_file': odometry_params(out_dir, context),
                'backend_params_files': [GRAPH_PARAM, extra],
                'sensor_qos_reliable': True, 'level_scan_topic': LEVEL_SCAN,
                'scan_min_range':
                    float(LaunchConfiguration('scan_min_range').perform(context)),
                'start': LaunchConfiguration('start')}])]
    nav2_parameters = NAV2_PARAM
    if LaunchConfiguration('goals').perform(context):
        nav2_parameters = stored_map_parameters(out_dir)
        goals = ExecuteProcess(
            cmd=[PYTHON, os.path.join(HERE, 'stored_map_drive.py'), '--ros-args',
                 '-p', 'use_sim_time:=true', '-p', ['goals:=', LaunchConfiguration('goals')],
                 '-p', ['initial_pose:=', LaunchConfiguration('initial_pose')],
                 '-p', ['repeat_seconds:=', LaunchConfiguration('repeat_seconds')],
                 '-p', f'out_dir:={out_dir}'], output='screen')
    else:
        persistent = LaunchConfiguration('persistent').perform(context) == 'true'
        goals = Node(
            package='lidarslam_active', executable='exploration_node', name='lidarslam_active',
            parameters=[EXPLORATION_PARAM, {
                'use_sim_time': True, 'global_frame': 'odom', 'robot_frame': 'livox_frame',
                'inflation_radius': 0.8,
                **(PERSISTENT if persistent else {})}],
            remappings=[('cloud', '/rko_lio/frame')], output='screen')
    loop_ms = int(LaunchConfiguration('bt_loop_ms').perform(context))
    if loop_ms != 10:
        nav2_parameters = slower_tree(nav2_parameters, out_dir, loop_ms)
    composed = LaunchConfiguration('nav2_composed').perform(context) == 'true'
    return [
        bridge,
        *slam,
        goals,
        *(navigation_nodes(nav2_parameters, bridge, composed) if navigator == 'nav2'
          else [ExecuteProcess(
            cmd=[PYTHON, os.path.join(HERE, 'path_follower.py'), '--ros-args',
                 '-p', 'use_sim_time:=true', '-p', ['speed:=', LaunchConfiguration('speed')]],
            output='log')]),
        RegisterEventHandler(OnProcessExit(target_action=bridge,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ]


def generate_launch_description():
    """Declare the run's arguments (defaults: the roadmap's demonstration run)."""
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='tunnel_loop'),
        DeclareLaunchArgument('seed', default_value='1'),
        DeclareLaunchArgument('pilaster_spacing', default_value='30'),
        DeclareLaunchArgument('max_seconds', default_value='900.0'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0'),
        DeclareLaunchArgument('speed', default_value='1.0'),
        DeclareLaunchArgument('navigator', default_value='follower',
                              description="'follower' (pure pursuit) or 'nav2'"),
        DeclareLaunchArgument('nav2_composed', default_value='false',
                              description='nav2: all its servers in one process'),
        DeclareLaunchArgument('bt_loop_ms', default_value='10',
                              description="nav2: period of the BT navigator's loop [ms]"),
        DeclareLaunchArgument('long_running', default_value='false',
                              description='load lidarslam_long_running.yaml after the preset'),
        DeclareLaunchArgument('store', default_value='',
                              description='run lidarslam_lifelong on this store instead of '
                                          'RKO-LIO and graph_based_slam'),
        DeclareLaunchArgument('start', default_value='initial_pose',
                              description="lidarslam_lifelong's start mode"),
        DeclareLaunchArgument('drop_covered', default_value='false',
                              description='lidarslam_lifelong keeps a place driven again once'),
        DeclareLaunchArgument('detect_changes', default_value='false',
                              description='lifelong: take what is gone out of the stored map'),
        DeclareLaunchArgument('drop_stored', default_value='false',
                              description='lidarslam_lifelong adds only what the store lacks'),
        DeclareLaunchArgument('drop_moving', default_value='false',
                              description='lifelong: leave out what moved, such as people'),
        DeclareLaunchArgument('compact_windows', default_value='false',
                              description='lifelong: store the scans it is located with smaller'),
        DeclareLaunchArgument('window_sessions', default_value='0',
                              description='lifelong: keep those scans of the latest runs only'),
        DeclareLaunchArgument('scan_min_range', default_value='0.3',
                              description='with a store: the closest points Nav2 gets [m]'),
        DeclareLaunchArgument('goals', default_value='',
                              description='drive to these map-frame goals ([x,y,x,y,...]) on the '
                                          'stored map instead of exploring; needs nav2'),
        DeclareLaunchArgument('repeat_seconds', default_value='0.0',
                              description='with goals: visit them again for this long'),
        DeclareLaunchArgument('robot_start', default_value='[0.0]',
                              description='[x,y,yaw] in the world instead of its own start'),
        DeclareLaunchArgument('map_start', default_value='[0.0]',
                              description="[x,y,yaw] where the stored map's first run started"),
        DeclareLaunchArgument('crates', default_value='[0.0]',
                              description='[x,y,size,height,...] in the world: boxes to add'),
        DeclareLaunchArgument('people', default_value='0',
                              description='how many people walk about (people.py)'),
        DeclareLaunchArgument('ignore_walking', default_value='false',
                              description='lifelong: the odometry does not align to people'),
        DeclareLaunchArgument('odometry_threads', default_value='0',
                              description='lifelong: threads of the odometry (0: all cores)'),
        DeclareLaunchArgument('events_executor', default_value='false',
                              description='lifelong: receive with the executor in C++'),
        DeclareLaunchArgument('malloc_arenas', default_value='0',
                              description='lifelong: 1 for less memory (0: as glibc does)'),
        DeclareLaunchArgument('inertial_window', default_value='false',
                              description='lifelong: the odometry fits its speed to 10 s of IMU'),
        DeclareLaunchArgument('persistent', default_value='false',
                              description='the explorer copes with people and missed goals'),
        DeclareLaunchArgument('person_beside', default_value='false',
                              description='somebody walks beside the robot and comes closer'),
        DeclareLaunchArgument('initial_pose', default_value='[0.0,0.0,0.0]',
                              description='with goals: the pose given on /initialpose'),
        DeclareLaunchArgument('out_dir', default_value='/tmp/active_slam_ros2'),
        OpaqueFunction(function=nodes),
    ])
