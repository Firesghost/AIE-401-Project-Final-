"""Send the delivery robot to one or more named stations with Nav2.

    ros2 run autonomous_delivery_robot go_to packing
    ros2 run autonomous_delivery_robot go_to packing dispatch charging
    ros2 run autonomous_delivery_robot go_to --list

Stations are read from config/stations.yaml. Stations are visited in the
order given. If Nav2 gives up on a leg, that leg is retried (--retries, default 1).
Exit code is 0 when every station was reached and 1 otherwise.
"""
import argparse
import math
import os
import sys

import yaml


def stations_file():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(
        get_package_share_directory('autonomous_delivery_robot'), 'config', 'stations.yaml')


def load_stations(path):
    with open(path) as f:
        data = yaml.safe_load(f)
    stations = data['stations']
    for name, s in stations.items():
        for key in ('x', 'y', 'yaw'):
            if key not in s:
                raise ValueError(f'station "{name}" is missing "{key}" in {path}')
    return stations


def yaw_to_quaternion(yaw):
    """Return (z, w) of a quaternion for a rotation of `yaw` radians about Z."""
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def make_pose(navigator, station):
    from geometry_msgs.msg import PoseStamped
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(station['x'])
    pose.pose.position.y = float(station['y'])
    pose.pose.orientation.z, pose.pose.orientation.w = yaw_to_quaternion(float(station['yaw']))
    return pose


def node_running(node, name, wait=3.0):
    """True if a node called `name` shows up within `wait` seconds."""
    import time

    import rclpy
    end = time.monotonic() + wait
    while time.monotonic() < end:
        if name in node.get_node_names():
            return True
        rclpy.spin_once(node, timeout_sec=0.2)
    return False


def drive_to(navigator, name, station, timeout):
    """Drive to one station. Returns True on arrival."""
    from nav2_simple_commander.robot_navigator import TaskResult

    goal = make_pose(navigator, station)
    navigator.info(f'Driving to {name} ({station["x"]:.2f}, {station["y"]:.2f})')
    if navigator.goToPose(goal) in (None, False):
        navigator.error('Nav2 rejected the goal')
        return False

    start = navigator.get_clock().now()
    last_print = start
    while not navigator.isTaskComplete():
        now = navigator.get_clock().now()
        feedback = navigator.getFeedback()
        if feedback and (now - last_print).nanoseconds > 2e9:
            navigator.info(f'{feedback.distance_remaining:5.2f} m to {name}')
            last_print = now
        if (now - start).nanoseconds > timeout * 1e9:
            navigator.warn('Timed out, cancelling')
            navigator.cancelTask()

    return navigator.getResult() == TaskResult.SUCCEEDED


def main(argv=None):
    import rclpy
    from rclpy.utilities import remove_ros_args

    args_in = remove_ros_args(sys.argv if argv is None else argv)[1:]
    parser = argparse.ArgumentParser(description='Drive the delivery robot to stations.')
    parser.add_argument('stations', nargs='*', help='station names in visiting order, e.g. packing dispatch')
    parser.add_argument('--list', action='store_true', help='list stations and exit')
    parser.add_argument('--stations-file', default=None, help='override stations.yaml')
    parser.add_argument('--timeout', type=float, default=600.0,
                        help='give up on a leg after this many (simulated) seconds (default 600)')
    parser.add_argument('--retries', type=int, default=1,
                        help='extra attempts per station if Nav2 gives up (default 1)')
    args = parser.parse_args(args_in)

    stations = load_stations(args.stations_file or stations_file())
    if args.list or not args.stations:
        for name, s in stations.items():
            print(f'{name:10s}  x={s["x"]:6.2f}  y={s["y"]:6.2f}  yaw={s["yaw"]:5.2f}')
        return 0 if args.list else 1
    unknown = [s for s in args.stations if s not in stations]
    if unknown:
        print(f'Unknown station(s): {", ".join(unknown)}. Known: {", ".join(stations)}',
              file=sys.stderr)
        return 1

    from nav2_simple_commander.robot_navigator import BasicNavigator

    rclpy.init()
    navigator = BasicNavigator(node_name='delivery_go_to')
    try:
        # AMCL takes its starting pose from nav2_params.yaml (set at launch to the
        # spawn pose). Mark it as received so BasicNavigator does not publish its
        # own default (0, 0) initial pose and teleport AMCL.
        navigator.initial_pose_received = True
        # With localization:=odom there is no AMCL node; only wait for AMCL if it runs.
        localizer = 'amcl' if node_running(navigator, 'amcl') else 'robot_localization'
        navigator.waitUntilNav2Active(navigator='bt_navigator', localizer=localizer)

        for name in args.stations:
            for attempt in range(1 + max(0, args.retries)):
                if attempt:
                    navigator.warn(f'Retrying {name} (attempt {attempt + 1})')
                if drive_to(navigator, name, stations[name], args.timeout):
                    navigator.info(f'Arrived at {name}')
                    break
            else:
                navigator.error(f'Did not reach {name}')
                return 1
        if len(args.stations) > 1:
            navigator.info(f'Visited all {len(args.stations)} stations')
        return 0
    except KeyboardInterrupt:
        navigator.cancelTask()
        return 1
    finally:
        navigator.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
