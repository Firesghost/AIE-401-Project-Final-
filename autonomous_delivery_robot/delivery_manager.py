"""Sprint 3: delivery manager node.

Takes delivery orders, runs them one after another (first in, first out) and
reports every step. For each order the robot

    drives to the pickup station -> loads -> drives to the dropoff station -> unloads

and when the queue is empty it drives back to the charging station.

Topics
    /delivery_requests      in   std_msgs/String  new order, e.g. "receiving packing Parts crate"
                                                  or {"pickup": ..., "dropoff": ..., "item": ...}
    /delivery_notifications out  std_msgs/String  JSON event for every step (see EVENTS)
    /delivery_status        out  std_msgs/String  JSON summary of the queue (latched)
    /delivery_markers       out  MarkerArray      stations, current order and messages for RViz

Parameters
    orders_file      YAML file with orders to queue at start ('' = none)
    stations_file    stations YAML ('' = the package's config/stations.yaml)
    home_station     where the robot waits when idle (default charging)
    handling_time    seconds spent loading / unloading (default 3.0)
    return_home      drive home when the queue is empty (default true)
    retries          extra attempts per leg if Nav2 gives up (default 1)
    leg_timeout      give up on one leg after this many seconds (default 600)
    localizer        'amcl' to also wait for AMCL at start, else 'none'
"""
import json
import time

import rclpy
import yaml
from geometry_msgs.msg import Point
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_simple_commander.robot_navigator import BasicNavigator
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from autonomous_delivery_robot import delivery_queue as dq
from autonomous_delivery_robot.go_to import drive_to, load_stations, stations_file

# Events published on /delivery_notifications (field "event").
EVENTS = ('ready', 'order_received', 'order_rejected', 'heading_to_pickup', 'loading',
          'picked_up', 'heading_to_dropoff', 'unloading', 'delivered', 'failed',
          'returning_home', 'at_home', 'all_done')

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


def load_orders_file(path):
    """Read orders: [{pickup, dropoff, item?}, ...] from a YAML file."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    orders = data.get('orders', data if isinstance(data, list) else [])
    result = []
    for i, o in enumerate(orders, 1):
        if not isinstance(o, dict) or 'pickup' not in o or 'dropoff' not in o:
            raise dq.OrderError(f'{path}: order {i} needs "pickup" and "dropoff"')
        result.append((str(o['pickup']), str(o['dropoff']), str(o.get('item', '') or '')))
    return result


class DeliveryManager(BasicNavigator):
    """The manager is itself the Nav2 navigator (BasicNavigator is a ROS node).

    Everything runs in one thread: while BasicNavigator waits for Nav2 it spins
    this node, so new orders, the status timer and RViz markers keep working
    while the robot drives.
    """

    def __init__(self):
        super().__init__(node_name='delivery_manager')
        self.declare_parameter('orders_file', '')
        self.declare_parameter('stations_file', '')
        self.declare_parameter('home_station', 'charging')
        self.declare_parameter('handling_time', 3.0)
        self.declare_parameter('return_home', True)
        self.declare_parameter('retries', 1)
        self.declare_parameter('leg_timeout', 600.0)
        self.declare_parameter('localizer', 'none')

        path = self.get_parameter('stations_file').value or stations_file()
        self.stations = load_stations(path)
        self.home = self.get_parameter('home_station').value
        if self.home not in self.stations:
            raise ValueError(f'home_station "{self.home}" is not in {path}')
        self.queue = dq.DeliveryQueue(self.stations)

        self.notify_pub = self.create_publisher(String, 'delivery_notifications', 50)
        self.status_pub = self.create_publisher(String, 'delivery_status', LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, 'delivery_markers', LATCHED)
        self.create_subscription(String, 'delivery_requests', self.on_request, 20)

        self.robot_at = self.home          # the robot starts on the charging station
        self.deliveries_ready = False
        self.banner = ('Waiting for Nav2...', 0.0)

        # Orders from orders_file are queued once Nav2 is ready (see run), so the
        # notifier and other listeners are connected and receive every event.
        self.startup_orders = []
        orders_file = self.get_parameter('orders_file').value
        if orders_file:
            self.startup_orders = load_orders_file(orders_file)

        self.create_timer(1.0, self.publish_markers_and_status)

    # ------------------------------------------------------------------ helpers
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def notify(self, event, message, order=None):
        payload = {'event': event, 'message': message, 'time': round(self.now(), 2),
                   'summary': self.queue.summary()}
        if order is not None:
            payload['order'] = order.as_dict()
        self.notify_pub.publish(String(data=json.dumps(payload)))
        # separate calls: rclpy does not allow one call site to log at two levels
        if event in ('failed', 'order_rejected'):
            self.get_logger().warning(message)
        else:
            self.get_logger().info(message)
        self.banner = (message, time.monotonic())
        self.publish_markers_and_status()

    def add_order(self, pickup, dropoff, item=''):
        try:
            order = self.queue.add(pickup, dropoff, item, now=self.now())
        except dq.OrderError as e:
            self.notify('order_rejected', f'Order rejected: {e}')
            return None
        waiting = len(self.queue.waiting())
        self.notify('order_received',
                    f'New order {order.label} ({waiting} waiting)', order)
        return order

    def on_request(self, msg):
        try:
            pickup, dropoff, item = dq.parse_order_text(msg.data)
        except dq.OrderError as e:
            self.notify('order_rejected', f'Order rejected: {e}')
            return
        self.add_order(pickup, dropoff, item)

    # ------------------------------------------------------------- the worker
    def spin_for(self, seconds):
        """Keep handling requests and timers for `seconds`."""
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    # ---- robust Nav2 communication -----------------------------------------
    # The manager normally starts before Nav2. A request sent right after a
    # server appears can be lost while discovery is still finishing, and
    # BasicNavigator's own waits have no timeout. These versions time out,
    # reconnect and try again.

    def wait_until_active(self, node_name):
        """Wait until the lifecycle node `node_name` reports 'active'."""
        last_note = 0.0
        while rclpy.ok():
            client = self.create_client(GetState, f'{node_name}/get_state')
            try:
                if client.wait_for_service(timeout_sec=2.0):
                    self.spin_for(1.0)          # let discovery finish both ways
                    future = client.call_async(GetState.Request())
                    rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
                    result = future.result() if future.done() else None
                    if result and result.current_state.label == 'active':
                        return
            finally:
                self.destroy_client(client)
            if time.monotonic() - last_note > 10.0:
                self.info(f'Waiting for {node_name} to become active...')
                last_note = time.monotonic()
            self.spin_for(1.0)

    def reconnect_navigation(self):
        self.nav_to_pose_client.destroy()
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        while rclpy.ok() and not self.nav_to_pose_client.wait_for_server(timeout_sec=2.0):
            self.info('Waiting for the navigate_to_pose action server...')
        self.spin_for(1.5)

    def goToPose(self, pose, behavior_tree=''):
        """BasicNavigator.goToPose with a timeout: resend if Nav2 does not answer."""
        if hasattr(self, 'clearPreviousState'):
            self.clearPreviousState()
        self.feedback = None
        self.status = None
        for attempt in range(3):
            if attempt:
                self.warn('Nav2 did not answer the goal, reconnecting and resending')
                self.reconnect_navigation()
            while not self.nav_to_pose_client.wait_for_server(timeout_sec=1.0):
                self.info('navigate_to_pose action server not available, waiting...')
            goal = NavigateToPose.Goal()
            goal.pose = pose
            goal.behavior_tree = behavior_tree
            self.info(f'Navigating to goal: {pose.pose.position.x:.2f} '
                      f'{pose.pose.position.y:.2f}')
            future = self.nav_to_pose_client.send_goal_async(goal, self._feedbackCallback)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            if not future.done():
                continue
            self.goal_handle = future.result()
            if not self.goal_handle or not self.goal_handle.accepted:
                self.error('Nav2 rejected the goal')
                return None
            self.result_future = self.goal_handle.get_result_async()
            return True
        return None

    def drive(self, station):
        """Drive to a station, retrying if Nav2 gives up. True on arrival."""
        retries = int(self.get_parameter('retries').value)
        timeout = float(self.get_parameter('leg_timeout').value)
        for attempt in range(1 + max(0, retries)):
            if attempt:
                self.get_logger().warning(f'Retrying {station} (attempt {attempt + 1})')
            if drive_to(self, station, self.stations[station], timeout):
                self.robot_at = station
                return True
        return False

    def run(self):
        # AMCL (if used) gets its start pose from the launch file; stop
        # BasicNavigator from publishing its own (0, 0) initial pose.
        self.initial_pose_received = True
        if self.get_parameter('localizer').value == 'amcl':
            self.wait_until_active('amcl')
        self.wait_until_active('bt_navigator')
        self.info('Nav2 is ready for use!')
        # This node usually starts before Nav2, so its NavigateToPose client was
        # created before the server existed. Open a fresh one now that Nav2 is up.
        self.reconnect_navigation()
        self.deliveries_ready = True
        self.notify('ready', 'Delivery robot ready. Waiting for orders.')
        for pickup, dropoff, item in self.startup_orders:
            self.add_order(pickup, dropoff, item)

        handling = float(self.get_parameter('handling_time').value)
        idle_since = time.monotonic()
        while rclpy.ok():
            order = self.queue.next_order(timeout=0)
            if order is None:
                self.spin_for(0.5)
                idle = time.monotonic() - idle_since
                if (self.get_parameter('return_home').value and self.robot_at != self.home
                        and idle > 2.0 and not self.queue.waiting()):
                    self.notify('returning_home',
                                f'All orders done. Returning to {self.home}.')
                    if self.drive(self.home):
                        s = self.queue.summary()
                        self.notify('at_home', f'Back at {self.home}.')
                        self.notify('all_done',
                                    f'Finished: {s["delivered"]} delivered, '
                                    f'{s["failed"]} failed.')
                continue

            self.queue.set_state(order, dq.TO_PICKUP, now=self.now())
            self.notify('heading_to_pickup',
                        f'Order #{order.id}: heading to {order.pickup} to pick up '
                        f'{order.item or "the package"}', order)
            if not self.drive(order.pickup):
                self.fail(order, f'could not reach pickup station {order.pickup}')
                idle_since = time.monotonic()
                continue

            self.queue.set_state(order, dq.LOADING)
            self.notify('loading', f'Order #{order.id}: loading at {order.pickup}', order)
            self.spin_for(handling)
            self.notify('picked_up', f'Order #{order.id}: picked up at {order.pickup}', order)

            self.queue.set_state(order, dq.TO_DROPOFF)
            self.notify('heading_to_dropoff',
                        f'Order #{order.id}: heading to {order.dropoff}', order)
            if not self.drive(order.dropoff):
                self.fail(order, f'could not reach dropoff station {order.dropoff}')
                idle_since = time.monotonic()
                continue

            self.queue.set_state(order, dq.UNLOADING)
            self.notify('unloading', f'Order #{order.id}: unloading at {order.dropoff}', order)
            self.spin_for(handling)
            self.queue.set_state(order, dq.DELIVERED, now=self.now())
            self.notify('delivered',
                        f'Delivery #{order.id} done: {order.item or "package"} '
                        f'delivered to {order.dropoff} in {order.duration:.0f} s', order)
            idle_since = time.monotonic()

    def fail(self, order, reason):
        self.queue.set_state(order, dq.FAILED, now=self.now(), reason=reason)
        self.notify('failed', f'Delivery #{order.id} FAILED: {reason}', order)

    # ------------------------------------------------------------ RViz/status
    def publish_markers_and_status(self):
        active = self.queue.active()
        summary = self.queue.summary()
        status = {'ready': self.deliveries_ready, 'robot_at': self.robot_at, 'summary': summary,
                  'active': active.as_dict() if active else None,
                  'queue': [o.as_dict() for o in self.queue.waiting()]}
        self.status_pub.publish(String(data=json.dumps(status)))

        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()

        def marker(mid, mtype, x, y, z, color, scale, text=''):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = 'deliveries', mid, mtype, Marker.ADD
            m.pose.position = Point(x=float(x), y=float(y), z=float(z))
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=color[3])
            m.text = text
            return m

        grey, orange, green = (0.55, 0.55, 0.6, 0.8), (0.95, 0.55, 0.1, 0.95), \
            (0.1, 0.75, 0.3, 0.95)
        for i, (name, s) in enumerate(self.stations.items()):
            color = grey
            if active and name == active.pickup and active.state in (dq.TO_PICKUP, dq.LOADING):
                color = orange
            elif active and name == active.dropoff:
                color = green
            markers.markers.append(marker(10 + i, Marker.CYLINDER, s['x'], s['y'], 0.03,
                                          color, (0.8, 0.8, 0.06)))
            markers.markers.append(marker(30 + i, Marker.TEXT_VIEW_FACING, s['x'], s['y'],
                                          1.0, (1, 1, 1, 1), (0, 0, 0.5), name))

        line1 = (f'Order {active.label}: {active.state.replace("_", " ")}' if active
                 else ('Idle at ' + self.robot_at if self.deliveries_ready else 'Starting...'))
        line2 = (f'queued {summary["queued"]}  delivered {summary["delivered"]}  '
                 f'failed {summary["failed"]}')
        markers.markers.append(marker(1, Marker.TEXT_VIEW_FACING, 0.0, 11.4, 1.0,
                                      (1, 1, 1, 1), (0, 0, 0.6), line1))
        markers.markers.append(marker(2, Marker.TEXT_VIEW_FACING, 0.0, 10.7, 1.0,
                                      (0.8, 0.9, 1, 1), (0, 0, 0.45), line2))
        text, since = self.banner
        show = text if time.monotonic() - since < 8.0 else ''
        markers.markers.append(marker(3, Marker.TEXT_VIEW_FACING, 0.0, -11.2, 1.0,
                                      (1.0, 0.85, 0.3, 1), (0, 0, 0.5), show))
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = DeliveryManager()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cancelTask()
        except Exception:  # noqa: BLE001 - shutting down anyway
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
