"""Sprint 3: everything from Sprint 2 plus the delivery manager and notifier.

    ros2 launch autonomous_delivery_robot delivery.launch.py            # wait for orders
    ros2 launch autonomous_delivery_robot delivery.launch.py demo:=true  # run config/orders.yaml

Send more orders while it runs:

    ros2 run autonomous_delivery_robot deliver returns dispatch "Spare battery"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _delivery_nodes(context):
    pkg = get_package_share_directory('autonomous_delivery_robot')
    orders_file = LaunchConfiguration('orders_file').perform(context)
    if not orders_file and LaunchConfiguration('demo').perform(context).lower() == 'true':
        orders_file = os.path.join(pkg, 'config', 'orders.yaml')
    localization = LaunchConfiguration('localization').perform(context).lower()

    manager = Node(
        # No name= here: a node-name remap would also rename the navigation
        # helper node that runs inside the same process.
        package='autonomous_delivery_robot', executable='delivery_manager',
        output='screen', emulate_tty=True,
        parameters=[{
            'use_sim_time': True,
            'orders_file': orders_file,
            'handling_time': float(LaunchConfiguration('handling_time').perform(context)),
            'return_home': LaunchConfiguration('return_home').perform(context).lower() == 'true',
            'localizer': 'amcl' if localization == 'amcl' else 'none',
        }],
    )
    notifier = Node(
        package='autonomous_delivery_robot', executable='delivery_notifier',
        output='screen', emulate_tty=True,
        parameters=[{'use_sim_time': True}],
    )
    return [manager, notifier]


def generate_launch_description():
    pkg = get_package_share_directory('autonomous_delivery_robot')
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'navigation.launch.py')),
        launch_arguments={
            'localization': LaunchConfiguration('localization'),
            'headless': LaunchConfiguration('headless'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'nav2_delay': LaunchConfiguration('nav2_delay'),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('demo', default_value='false',
                              description='true: queue the demo orders in config/orders.yaml'),
        DeclareLaunchArgument('orders_file', default_value='',
                              description='YAML file with orders to queue at start'),
        DeclareLaunchArgument('handling_time', default_value='3.0',
                              description='Seconds for loading and unloading'),
        DeclareLaunchArgument('return_home', default_value='true',
                              description='Return to the charging station when idle'),
        DeclareLaunchArgument('localization', default_value='odom',
                              description="'odom' (exact simulator pose) or 'amcl' (LiDAR)"),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('nav2_delay', default_value='8.0'),
        navigation,
        OpaqueFunction(function=_delivery_nodes),
    ])
