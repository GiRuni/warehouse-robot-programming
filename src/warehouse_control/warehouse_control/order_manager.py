import math
from dataclasses import dataclass

import rclpy
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Float32
from std_srvs.srv import SetBool
from warehouse_interfaces.action import GoToPoint
from warehouse_interfaces.msg import OrderStatus, RobotStatus
from warehouse_interfaces.srv import CancelOrder, SubmitOrder

STATE_NAMES = {
    RobotStatus.IDLE: 'IDLE',
    RobotStatus.TO_PICKUP: 'TO_PICKUP',
    RobotStatus.LOADING: 'LOADING',
    RobotStatus.TO_DROPOFF: 'TO_DROPOFF',
    RobotStatus.UNLOADING: 'UNLOADING',
    RobotStatus.TO_CHARGER: 'TO_CHARGER',
    RobotStatus.CHARGING: 'CHARGING',
}

ORDER_NAMES = {
    OrderStatus.QUEUED: 'QUEUED',
    OrderStatus.IN_PROGRESS: 'IN_PROGRESS',
    OrderStatus.DELIVERED: 'DELIVERED',
    OrderStatus.CANCELLED: 'CANCELLED',
    OrderStatus.FAILED: 'FAILED',
}


@dataclass
class Order:
    order_id: int
    pickup: str
    dropoff: str
    status: int = OrderStatus.QUEUED
    info: str = 'queued'


class OrderManager(Node):
    def __init__(self):
        super().__init__('order_manager')
        self.declare_parameter('station_names', ['charger', 'A', 'B', 'C'])
        self.declare_parameter('station_x', [0.0, 3.0, 3.0, 6.0])
        self.declare_parameter('station_y', [0.0, 2.0, -2.0, 0.0])
        self.declare_parameter('load_time', 2.0)
        self.declare_parameter('unload_time', 2.0)
        self.declare_parameter('max_queue', 5)
        self.declare_parameter('low_battery_threshold', 35.0)
        self.declare_parameter('full_battery_threshold', 95.0)
        self.declare_parameter('dock_settle_time', 1.0)
        self.declare_parameter('charge_timeout', 120.0)
        self.declare_parameter('charge_retry_delay', 5.0)
        self.declare_parameter('demo_order_enabled', False)
        self.declare_parameter('demo_order_pickup', 'A')
        self.declare_parameter('demo_order_dropoff', 'B')
        self.declare_parameter('demo_order_delay', 3.0)

        self.stations = self.load_stations()
        self.state = RobotStatus.IDLE
        self.state_since = 0.0
        self.queue = []
        self.current = None
        self.next_id = 1
        self.battery = -1.0
        self.odom = None
        self.start_time = None
        self.demo_done = False
        self.nav_serial = 0
        self.nav_handle = None
        self.waiting_reason = None
        self.cancelling = False
        self.finished = {}
        self.docked_at = None
        self.charge_pending = False
        self.charge_started = 0.0
        self.charge_retry_at = 0.0

        self.nav_client = ActionClient(self, GoToPoint, 'go_to_point')
        self.charging_client = self.create_client(SetBool, 'set_charging')
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(Float32, 'battery_level', self.on_battery, 10)
        self.status_pub = self.create_publisher(RobotStatus, 'robot_status', 10)
        self.order_pub = self.create_publisher(OrderStatus, 'order_status', 10)
        self.create_service(SubmitOrder, 'submit_order', self.on_submit_order)
        self.create_service(CancelOrder, 'cancel_order', self.on_cancel_order)
        self.create_timer(0.1, self.tick)
        self.create_timer(0.5, self.publish_status)
        self.get_logger().info(
            f'order_manager ready: stations {", ".join(self.stations)}; '
            'services /submit_order, /cancel_order')

    def load_stations(self):
        names = list(self.get_parameter('station_names').value)
        xs = list(self.get_parameter('station_x').value)
        ys = list(self.get_parameter('station_y').value)
        if not (len(names) == len(xs) == len(ys)):
            raise ValueError('station_names, station_x and station_y must have the same length')
        return {name: (float(x), float(y)) for name, x, y in zip(names, xs, ys)}

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def number(self, name):
        return float(self.get_parameter(name).value)

    def on_odom(self, msg):
        self.odom = msg

    def on_battery(self, msg):
        self.battery = float(msg.data)

    # ---------------------------------------------------------------- orders

    def add_order(self, pickup, dropoff):
        for station in (pickup, dropoff):
            if station not in self.stations or station == 'charger':
                return None, f'unknown or not allowed station "{station}"'
        if pickup == dropoff:
            return None, 'pickup and dropoff must be different'
        max_queue = int(self.get_parameter('max_queue').value)
        if len(self.queue) >= max_queue:
            return None, f'queue full ({max_queue} orders waiting)'
        order = Order(self.next_id, pickup, dropoff)
        self.next_id += 1
        self.queue.append(order)
        self.publish_order(order)
        self.get_logger().info(f'order {order.order_id} queued: {pickup} -> {dropoff}')
        return order, 'queued'

    def on_submit_order(self, request, response):
        order, message = self.add_order(request.pickup_station, request.dropoff_station)
        response.accepted = order is not None
        response.order_id = order.order_id if order else 0
        response.message = message
        if order is None:
            self.get_logger().warning(f'order refused: {message}')
        return response

    def on_cancel_order(self, request, response):
        order_id = int(request.order_id)
        if self.current is not None and self.current.order_id == order_id:
            if self.cancelling:
                response.success = False
                response.message = f'order {order_id} is already being canceled'
            else:
                self.cancel_current()
                response.success = True
                response.message = f'order {order_id} is being canceled'
            return response
        for order in self.queue:
            if order.order_id == order_id:
                self.queue.remove(order)
                order.status = OrderStatus.CANCELLED
                order.info = 'canceled'
                self.finished[order_id] = order.status
                self.publish_order(order)
                self.get_logger().info(f'order {order_id}: removed from the queue')
                response.success = True
                response.message = f'order {order_id} removed from the queue'
                return response
        response.success = False
        if order_id in self.finished:
            response.message = (
                f'order {order_id} already finished ({ORDER_NAMES[self.finished[order_id]]})')
        else:
            response.message = f'unknown order id {order_id}'
        return response

    def cancel_current(self):
        if self.state in (RobotStatus.TO_PICKUP, RobotStatus.TO_DROPOFF):
            self.cancelling = True
            self.set_order_info('canceling')
            if self.nav_handle is not None:
                self.nav_handle.cancel_goal_async()
        else:
            self.close_order(OrderStatus.CANCELLED, 'canceled')

    # ----------------------------------------------------------- state machine

    def tick(self):
        now = self.now_s()
        if now <= 0.0:
            return
        if self.start_time is None:
            self.start_time = now

        if (self.get_parameter('demo_order_enabled').value and not self.demo_done
                and now - self.start_time >= self.number('demo_order_delay')):
            self.demo_done = True
            self.add_order(str(self.get_parameter('demo_order_pickup').value),
                           str(self.get_parameter('demo_order_dropoff').value))

        if self.state == RobotStatus.IDLE:
            if self.low_battery():
                if now >= self.charge_retry_at:
                    self.start_charging_trip()
            else:
                self.start_next_order()
        elif self.state == RobotStatus.LOADING:
            if now - self.state_since >= self.number('load_time'):
                self.set_order_info('going to dropoff')
                self.go_to(self.current.dropoff, RobotStatus.TO_DROPOFF)
        elif self.state == RobotStatus.UNLOADING:
            if now - self.state_since >= self.number('unload_time'):
                self.close_order(OrderStatus.DELIVERED, 'delivered')
        elif self.state == RobotStatus.TO_CHARGER:
            if (self.docked_at is not None and not self.charge_pending
                    and now - self.docked_at >= self.number('dock_settle_time')):
                self.request_charging(True)
        elif self.state == RobotStatus.CHARGING and not self.charge_pending:
            self.check_charging_end(now)

    def low_battery(self):
        return 0.0 <= self.battery < self.number('low_battery_threshold')

    def navigation_unavailable(self):
        reason = None
        if self.odom is None:
            reason = 'waiting for /odom'
        elif not self.nav_client.server_is_ready():
            reason = 'waiting for the /go_to_point action server'
        if reason is None:
            self.waiting_reason = None
            return False
        if reason != self.waiting_reason:
            self.get_logger().warning(reason)
            self.waiting_reason = reason
        return True

    def start_next_order(self):
        if not self.queue or self.navigation_unavailable():
            return
        self.current = self.queue.pop(0)
        self.current.status = OrderStatus.IN_PROGRESS
        self.set_order_info('going to pickup')
        self.go_to(self.current.pickup, RobotStatus.TO_PICKUP)

    def start_charging_trip(self):
        if self.navigation_unavailable():
            return
        self.get_logger().info(f'battery low ({self.battery:.1f} %): going to the charger')
        self.docked_at = None
        self.go_to('charger', RobotStatus.TO_CHARGER)

    def go_to(self, station, new_state):
        self.set_state(new_state)
        x, y = self.stations[station]
        goal = GoToPoint.Goal()
        goal.x = x
        goal.y = y
        label = f'order {self.current.order_id}' if self.current else 'charging trip'
        self.get_logger().info(f'{label}: go to {station} ({x:.1f}, {y:.1f})')
        self.nav_serial += 1
        serial = self.nav_serial
        future = self.nav_client.send_goal_async(goal, feedback_callback=self.on_feedback)
        future.add_done_callback(lambda f: self.on_goal_response(f, serial))

    def on_feedback(self, feedback_msg):
        remaining = feedback_msg.feedback.distance_remaining
        self.get_logger().info(f'distance remaining: {remaining:.2f} m', throttle_duration_sec=2.0)

    def on_goal_response(self, future, serial):
        if serial != self.nav_serial:
            return
        handle = future.result()
        if not handle.accepted:
            if self.cancelling:
                self.cancelling = False
                self.close_order(OrderStatus.CANCELLED, 'canceled')
            else:
                self.navigation_failed('navigation goal rejected')
            return
        self.nav_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_goal_result(f, serial))
        if self.cancelling:
            handle.cancel_goal_async()

    def on_goal_result(self, future, serial):
        if serial != self.nav_serial:
            return
        wrapper = future.result()
        self.nav_handle = None
        if self.cancelling:
            self.cancelling = False
            self.close_order(OrderStatus.CANCELLED, 'canceled')
            return
        if wrapper.status != GoalStatus.STATUS_SUCCEEDED or not wrapper.result.success:
            self.navigation_failed(f'navigation failed: {wrapper.result.message}')
            return
        if self.state == RobotStatus.TO_PICKUP:
            self.set_state(RobotStatus.LOADING)
            self.set_order_info('loading')
        elif self.state == RobotStatus.TO_DROPOFF:
            self.set_state(RobotStatus.UNLOADING)
            self.set_order_info('unloading')
        elif self.state == RobotStatus.TO_CHARGER:
            self.docked_at = self.now_s()

    def navigation_failed(self, reason):
        if self.current is not None:
            self.fail_order(reason)
        else:
            self.charging_failed(reason)

    def fail_order(self, reason):
        self.get_logger().error(f'order {self.current.order_id} failed: {reason}')
        self.close_order(OrderStatus.FAILED, reason)

    def close_order(self, status, info):
        order = self.current
        order.status = status
        order.info = info
        self.finished[order.order_id] = status
        self.publish_order(order)
        self.get_logger().info(f'order {order.order_id}: {info}')
        self.current = None
        self.set_state(RobotStatus.IDLE)

    # ---------------------------------------------------------------- charging

    def request_charging(self, enable):
        if not self.charging_client.service_is_ready():
            self.finish_charging_request(enable, False, '/set_charging is not available')
            return
        request = SetBool.Request()
        request.data = enable
        self.charge_pending = True
        future = self.charging_client.call_async(request)
        future.add_done_callback(lambda f: self.on_charging_response(f, enable))

    def on_charging_response(self, future, enable):
        response = future.result()
        self.finish_charging_request(enable, response.success, response.message)

    def finish_charging_request(self, enable, success, message):
        self.charge_pending = False
        if enable:
            if success:
                self.charge_started = self.now_s()
                self.get_logger().info(f'charging: {message}')
                self.set_state(RobotStatus.CHARGING)
            else:
                self.charging_failed(f'charging refused: {message}')
        else:
            if not success:
                self.get_logger().warning(f'could not stop charging: {message}')
            self.get_logger().info(f'charging finished at {self.battery:.1f} %')
            self.set_state(RobotStatus.IDLE)

    def check_charging_end(self, now):
        timed_out = now - self.charge_started > self.number('charge_timeout')
        if self.battery >= self.number('full_battery_threshold') or self.battery < 0.0:
            self.request_charging(False)
        elif timed_out:
            self.get_logger().error('charging timeout: the battery is not recovering')
            self.charge_retry_at = now + self.number('charge_retry_delay')
            self.request_charging(False)

    def charging_failed(self, reason):
        self.get_logger().error(f'charging trip failed: {reason}')
        self.charge_retry_at = self.now_s() + self.number('charge_retry_delay')
        self.docked_at = None
        self.set_state(RobotStatus.IDLE)

    # ------------------------------------------------------------------ status

    def set_order_info(self, info):
        self.current.info = info
        self.publish_order(self.current)

    def set_state(self, new_state):
        if new_state != self.state:
            self.get_logger().info(
                f'state: {STATE_NAMES[self.state]} -> {STATE_NAMES[new_state]}')
        self.state = new_state
        self.state_since = self.now_s()
        self.publish_status()

    def publish_order(self, order):
        msg = OrderStatus()
        msg.order_id = order.order_id
        msg.pickup_station = order.pickup
        msg.dropoff_station = order.dropoff
        msg.status = order.status
        msg.info = order.info
        self.order_pub.publish(msg)

    def publish_status(self):
        msg = RobotStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.state = self.state
        msg.battery_level = self.battery
        if self.odom is not None:
            pose = self.odom.pose.pose
            q = pose.orientation
            msg.x = pose.position.x
            msg.y = pose.position.y
            msg.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        msg.current_order_id = self.current.order_id if self.current else -1
        msg.queue_length = len(self.queue)
        self.status_pub.publish(msg)

    def cancel_navigation(self):
        if self.nav_handle is not None:
            self.nav_handle.cancel_goal_async()


def main():
    rclpy.init()
    node = OrderManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    try:
        node.cancel_navigation()
    except Exception:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
