"""Send delivery orders to the running delivery manager.

    ros2 run autonomous_delivery_robot deliver receiving packing "Parts crate"
    ros2 run autonomous_delivery_robot deliver --file my_orders.yaml
    ros2 run autonomous_delivery_robot deliver --status

Each order is confirmed (or rejected) by the delivery manager.
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String


def main(argv=None):
    args_in = remove_ros_args(sys.argv if argv is None else argv)[1:]
    parser = argparse.ArgumentParser(description='Send delivery orders to the robot.')
    parser.add_argument('pickup', nargs='?', help='pickup station')
    parser.add_argument('dropoff', nargs='?', help='dropoff station')
    parser.add_argument('item', nargs='*', help='what is delivered (optional)')
    parser.add_argument('--file', help='YAML file with orders: [{pickup, dropoff, item}]')
    parser.add_argument('--status', action='store_true', help='show the queue and exit')
    parser.add_argument('--wait', type=float, default=15.0,
                        help='seconds to wait for the delivery manager (default 15)')
    args = parser.parse_args(args_in)

    orders = []
    if args.file:
        from autonomous_delivery_robot.delivery_manager import load_orders_file
        orders = [{'pickup': p, 'dropoff': d, 'item': i} for p, d, i in load_orders_file(args.file)]
    elif args.pickup and args.dropoff:
        orders = [{'pickup': args.pickup, 'dropoff': args.dropoff, 'item': ' '.join(args.item)}]
    elif not args.status:
        parser.print_help()
        return 1

    rclpy.init()
    node = Node('deliver_cli')
    replies = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    status = []
    node.create_subscription(String, 'delivery_status', lambda m: status.append(m.data), latched)
    node.create_subscription(
        String, 'delivery_notifications',
        lambda m: replies.append(json.loads(m.data)), 50)
    pub = node.create_publisher(String, 'delivery_requests', 20)
    try:
        end = time.monotonic() + args.wait
        while pub.get_subscription_count() == 0 and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
        if pub.get_subscription_count() == 0:
            print('Delivery manager is not running. Start it with:\n'
                  '  ros2 launch autonomous_delivery_robot delivery.launch.py', file=sys.stderr)
            return 1

        if args.status:
            end = time.monotonic() + 3.0
            while not status and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.2)
            if not status:
                print('No status received.', file=sys.stderr)
                return 1
            s = json.loads(status[-1])
            print(f'Robot at: {s["robot_at"]}   ready: {s["ready"]}')
            print('Summary:', s['summary'])
            if s['active']:
                a = s['active']
                print(f'Active:  #{a["id"]} {a["pickup"]} -> {a["dropoff"]} ({a["state"]})')
            for o in s['queue']:
                print(f'Queued:  #{o["id"]} {o["pickup"]} -> {o["dropoff"]} {o["item"]}')
            return 0

        # let discovery finish both ways so the first message is not lost
        settle = time.monotonic() + 0.8
        while time.monotonic() < settle:
            rclpy.spin_once(node, timeout_sec=0.1)
        for order in orders:
            pub.publish(String(data=json.dumps(order)))
        # wait for a confirmation or rejection per order
        end = time.monotonic() + 5.0
        answered = lambda: sum(r.get('event') in ('order_received', 'order_rejected')
                               for r in replies)
        while answered() < len(orders) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
        ok = True
        for r in replies:
            if r.get('event') in ('order_received', 'order_rejected'):
                print(r['message'])
                ok &= r['event'] == 'order_received'
        if answered() < len(orders):
            print('Sent, but no confirmation received yet.')
        return 0 if ok else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
