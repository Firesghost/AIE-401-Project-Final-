"""Sprint 2: simulation + localization on the saved map + Nav2 + RViz.

    ros2 launch autonomous_delivery_robot navigation.launch.py
    ros2 launch autonomous_delivery_robot navigation.launch.py localization:=amcl

Then send the robot to stations from another terminal:

    ros2 run autonomous_delivery_robot go_to packing
    ros2 run autonomous_delivery_robot go_to packing dispatch charging

or click "Nav2 Goal" in RViz.

localization:=odom (default)
    The robot's position comes from the simulator (exact odometry, map frame =
    odom frame). Always reliable, also on slow computers and virtual machines.
localization:=amcl
    AMCL matches the LiDAR scans against the saved map, like a real robot.
    Needs a computer fast enough to process the scans in time.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _rviz_config(bringup):
    """Nav2's RViz view plus a 'Deliveries' display for the delivery markers."""
    default = os.path.join(bringup, 'rviz', 'nav2_default_view.rviz')
    try:
        with open(default) as f:
            config = yaml.safe_load(f)
        displays = config['Visualization Manager']['Displays']
        displays.append({
            'Class': 'rviz_default_plugins/MarkerArray',
            'Enabled': True,
            'Name': 'Deliveries',
            'Namespaces': {'deliveries': True},
            'Topic': {'Depth': 5, 'Durability Policy': 'Transient Local',
                      'History Policy': 'Keep Last', 'Reliability Policy': 'Reliable',
                      'Value': '/delivery_markers'},
            'Value': True,
        })
        tmp = tempfile.NamedTemporaryFile('w', prefix='delivery_rviz_', suffix='.rviz',
                                          delete=False)
        yaml.safe_dump(config, tmp, sort_keys=False)
        tmp.close()
        return tmp.name
    except (OSError, KeyError, TypeError, yaml.YAMLError):
        return default


def _start_nav2_and_rviz(context):
    localization = LaunchConfiguration('localization').perform(context).lower()
    if localization not in ('odom', 'amcl'):
        raise RuntimeError(f"localization must be 'odom' or 'amcl', not '{localization}'")
    map_yaml = LaunchConfiguration('map').perform(context)
    spawn = {k: float(LaunchConfiguration(f'spawn_{k}').perform(context))
             for k in ('x', 'y', 'yaw')}

    # Nav2 parameters, with AMCL's initial pose set to the spawn pose.
    with open(LaunchConfiguration('params_file').perform(context)) as f:
        params = yaml.safe_load(f)
    amcl = params['amcl']['ros__parameters']
    amcl['set_initial_pose'] = True
    amcl.setdefault('initial_pose', {}).update(spawn)
    tmp = tempfile.NamedTemporaryFile('w', prefix='delivery_nav2_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, tmp)
    tmp.close()

    bringup = get_package_share_directory('nav2_bringup')
    nav2_common = {
        'params_file': tmp.name,
        'use_sim_time': 'True',
        'autostart': 'True',
        # One process per Nav2 server instead of one shared single-threaded
        # container, so a slow machine/VM cannot starve the controller.
        'use_composition': 'False',
        # Keepout/speed zones are not used. Newer Nav2 starts them by default,
        # and a missing zone server blocks the whole Nav2 startup.
        'use_keepout_zones': 'False',
        'use_speed_zones': 'False',
    }

    if localization == 'amcl':
        nav2 = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'bringup_launch.py')),
            launch_arguments={**nav2_common, 'map': map_yaml, 'slam': 'False'}.items(),
        )]
    else:
        # The simulator's odometry is exact and its odom frame is the world
        # frame, which is also the map frame: map -> odom is the identity.
        nav2 = [Node(package='tf2_ros', executable='static_transform_publisher',
                     name='map_to_odom', output='log',
                     arguments=['--frame-id', 'map', '--child-frame-id', 'odom'],
                     parameters=[{'use_sim_time': True}])]
        with open(os.path.join(bringup, 'launch', 'bringup_launch.py')) as f:
            newer_nav2 = 'serve_static_map' in f.read()
        if newer_nav2:
            # Nav2 Kilted/Lyrical and newer: bringup can serve the map without AMCL.
            nav2.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'bringup_launch.py')),
                launch_arguments={**nav2_common, 'map': map_yaml, 'slam': 'False',
                                  'use_localization': 'False',
                                  'serve_static_map': 'True'}.items(),
            ))
        else:
            # Nav2 Jazzy: map server on its own, navigation_launch has its own
            # lifecycle manager.
            nav2 += [
                Node(package='nav2_map_server', executable='map_server', name='map_server',
                     output='screen',
                     parameters=[{'yaml_filename': map_yaml, 'use_sim_time': True}]),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_map', output='screen',
                     parameters=[{'use_sim_time': True, 'autostart': True,
                                  'node_names': ['map_server']}]),
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(bringup, 'launch', 'navigation_launch.py')),
                    launch_arguments=nav2_common.items(),
                ),
            ]

    rviz = Node(
        package='rviz2', executable='rviz2', output='log',
        arguments=['-d', _rviz_config(bringup)],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    delay = float(LaunchConfiguration('nav2_delay').perform(context))
    return [
        # Give Gazebo time to publish /clock, /scan and odometry first.
        TimerAction(period=delay, actions=nav2),
        # RViz after Nav2 has loaded the map, so the map always shows.
        TimerAction(period=delay + 8.0, actions=[rviz]),
    ]


def generate_launch_description():
    pkg = get_package_share_directory('autonomous_delivery_robot')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'spawn_x': LaunchConfiguration('spawn_x'),
            'spawn_y': LaunchConfiguration('spawn_y'),
            'spawn_yaw': LaunchConfiguration('spawn_yaw'),
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'localization', default_value='odom',
            description="'odom' (exact simulator pose, reliable everywhere) or 'amcl' (LiDAR)"),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(pkg, 'maps', 'logistics_warehouse_recovered.yaml')),
        DeclareLaunchArgument(
            'params_file', default_value=os.path.join(pkg, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('headless', default_value='true',
                              description='true: no Gazebo window (lighter). false: show Gazebo.'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('nav2_delay', default_value='8.0',
                              description='Seconds to wait for Gazebo before starting Nav2'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='-8.4'),
        DeclareLaunchArgument('spawn_yaw', default_value='1.5708'),
        sim,
        OpaqueFunction(function=_start_nav2_and_rviz),
    ])
