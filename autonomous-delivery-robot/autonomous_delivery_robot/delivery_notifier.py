"""Sprint 3: delivery notifier node.

Listens to /delivery_notifications and tells people what the robot is doing:

  * prints every event in the terminal,
  * shows an Ubuntu desktop popup when a delivery is done or fails
    (uses `notify-send`, if it is installed),
  * appends every event to a CSV log (default ~/.ros/delivery_log.csv).

Parameters
    log_file              CSV path ('' = no log)
    desktop_notifications true/false
"""
import csv
import json
import os
import shutil
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

POPUP_EVENTS = {'delivered', 'failed', 'all_done', 'order_rejected'}
ICONS = {'delivered': '[DELIVERED]', 'failed': '[FAILED]', 'order_received': '[NEW]',
         'order_rejected': '[REJECTED]', 'all_done': '[DONE]', 'ready': '[READY]'}


class DeliveryNotifier(Node):

    def __init__(self):
        super().__init__('delivery_notifier')
        self.declare_parameter('log_file', os.path.expanduser('~/.ros/delivery_log.csv'))
        self.declare_parameter('desktop_notifications', True)
        self.log_file = self.get_parameter('log_file').value
        self.popups = bool(self.get_parameter('desktop_notifications').value) and \
            shutil.which('notify-send') is not None
        if self.log_file:
            os.makedirs(os.path.dirname(self.log_file) or '.', exist_ok=True)
            if not os.path.exists(self.log_file):
                with open(self.log_file, 'w', newline='') as f:
                    csv.writer(f).writerow(['sim_time_s', 'event', 'order_id', 'pickup',
                                            'dropoff', 'item', 'duration_s', 'message'])
        self.create_subscription(String, 'delivery_notifications', self.on_event, 50)
        self.get_logger().info('Listening for delivery notifications'
                               + (f', logging to {self.log_file}' if self.log_file else ''))

    def on_event(self, msg):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning(f'Not a JSON notification: {msg.data}')
            return
        event = data.get('event', '?')
        message = data.get('message', '')
        order = data.get('order') or {}

        tag = ICONS.get(event, '')
        text = f'{tag} {message}'.strip()
        if event in ('failed', 'order_rejected'):
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)

        if self.log_file:
            with open(self.log_file, 'a', newline='') as f:
                csv.writer(f).writerow([data.get('time', ''), event, order.get('id', ''),
                                        order.get('pickup', ''), order.get('dropoff', ''),
                                        order.get('item', ''), order.get('duration_s', ''),
                                        message])

        if self.popups and event in POPUP_EVENTS:
            urgency = 'critical' if event in ('failed', 'order_rejected') else 'normal'
            try:
                subprocess.Popen(['notify-send', '-u', urgency, '-a', 'Delivery robot',
                                  'Delivery robot', message],
                                 stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            except OSError:
                self.popups = False


def main(args=None):
    rclpy.init(args=args)
    node = DeliveryNotifier()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
