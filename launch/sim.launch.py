"""Gazebo warehouse + delivery robot + ROS bridge + robot_state_publisher.

    ros2 launch autonomous_delivery_robot sim.launch.py               # no Gazebo window
    ros2 launch autonomous_delivery_robot sim.launch.py headless:=false   # with Gazebo window
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('autonomous_delivery_robot')
    world = os.path.join(pkg, 'worlds', 'logistics_warehouse.sdf')
    robot_sdf = os.path.join(pkg, 'models', 'delivery_robot', 'model.sdf')
    bridge_config = os.path.join(pkg, 'config', 'bridge.yaml')
    with open(os.path.join(pkg, 'urdf', 'delivery_robot.urdf')) as f:
        robot_description = f.read()

    headless = LaunchConfiguration('headless')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_yaw = LaunchConfiguration('spawn_yaw')

    # -r starts the simulation running. Headless (-s) runs only the Gazebo
    # server, rendering the sensors offscreen: no window, much less load.
    server_only = PythonExpression(
        ["'-s --headless-rendering ' if '", headless, "'.lower() == 'true' else ''"])
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', server_only, world],
                          'on_exit_shutdown': 'true'}.items(),
    )

    spawn = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-name', 'delivery_robot', '-file', robot_sdf,
                   '-x', spawn_x, '-y', spawn_y, '-z', '0.12', '-Y', spawn_yaw],
    )

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': bridge_config, 'use_sim_time': True}],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true',
                              description='true: no Gazebo window (lighter). false: show Gazebo.'),
        # Default spawn = charging station (see config/stations.yaml).
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='-8.4'),
        DeclareLaunchArgument('spawn_yaw', default_value='1.5708'),
        gazebo,
        spawn,
        bridge,
        robot_state_publisher,
    ])
