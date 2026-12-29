import math
import threading
import time
import traceback

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from warehouse_interfaces.action import GoToPoint

from warehouse_control.controller import PointController

PARAMS = {
    'max_linear': 0.5,
    'max_angular': 1.0,
    'min_linear': 0.05,
    'kp_linear': 1.0,
    'kp_angular': 2.0,
    'goal_tolerance': 0.15,
    'align_threshold': 0.4,
    'goal_timeout': 90.0,
    'odom_timeout': 3.0,
}


class GoToPointServer(Node):
    def __init__(self):
        super().__init__('go_to_point_server')
        for name, default in PARAMS.items():
            self.declare_parameter(name, default)

        self.group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.active = False
        self.odom = None
        self.odom_wall = 0.0

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(
            Odometry, 'odom', self.on_odom, 10, callback_group=self.group)
        self.server = ActionServer(
            self, GoToPoint, 'go_to_point',
            execute_callback=self.execute,
            goal_callback=self.on_goal,
            cancel_callback=self.on_cancel,
            callback_group=self.group)
        self.get_logger().info('go_to_point_server ready: action /go_to_point')

    def on_odom(self, msg):
        self.odom = msg
        self.odom_wall = time.monotonic()

    def params(self):
        return {name: float(self.get_parameter(name).value) for name in PARAMS}

    def pose(self):
        p = self.odom.pose.pose
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return p.position.x, p.position.y, yaw

    def on_goal(self, goal_request):
        x, y = goal_request.x, goal_request.y
        if self.odom is None:
            self.get_logger().warning(f'Goal ({x:.2f}, {y:.2f}) REJECTED: no /odom received yet')
            return GoalResponse.REJECT
        if not (math.isfinite(x) and math.isfinite(y)):
            self.get_logger().warning('Goal REJECTED: target is not a finite number')
            return GoalResponse.REJECT
        with self.lock:
            if self.active:
                self.get_logger().warning(
                    f'Goal ({x:.2f}, {y:.2f}) REJECTED: another goal is running (the robot keeps going to its target)')
                return GoalResponse.REJECT
            self.active = True
        self.get_logger().info(f'Goal ({x:.2f}, {y:.2f}) ACCEPTED')
        return GoalResponse.ACCEPT

    def on_cancel(self, goal_handle):
        self.get_logger().info('Cancel requested')
        return CancelResponse.ACCEPT

    def stop(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            time.sleep(0.02)

    def execute(self, goal_handle):
        gid = bytes(goal_handle.goal_id.uuid).hex()[:8]
        goal = goal_handle.request
        target = (goal.x, goal.y)
        controller = PointController()
        result = GoToPoint.Result()
        feedback = GoToPoint.Feedback()
        start = self.get_clock().now()
        tick = 0
        self.get_logger().info(f'[{gid}] executing: go to ({goal.x:.2f}, {goal.y:.2f})')
        try:
            while rclpy.ok():
                elapsed = (self.get_clock().now() - start).nanoseconds / 1e9
                p = self.params()
                result.elapsed_time = elapsed

                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.success = False
                    result.message = 'canceled'
                    self.get_logger().info(f'[{gid}] canceled')
                    return result

                if elapsed > p['goal_timeout']:
                    goal_handle.abort()
                    result.success = False
                    result.message = 'timeout'
                    self.get_logger().warning(f'[{gid}] aborted: timeout')
                    return result

                odom_age = time.monotonic() - self.odom_wall
                if odom_age > p['odom_timeout']:
                    goal_handle.abort()
                    result.success = False
                    result.message = 'odom lost'
                    self.get_logger().error(
                        f'[{gid}] aborted: no /odom for {odom_age:.1f} s, the robot is stopped')
                    return result

                v, w, dist, err = controller.step(self.pose(), target, p)

                if dist <= p['goal_tolerance']:
                    goal_handle.succeed()
                    result.success = True
                    result.message = 'arrived'
                    self.get_logger().info(f'[{gid}] reached in {elapsed:.1f} s')
                    return result

                cmd = Twist()
                cmd.linear.x = v
                cmd.angular.z = w
                self.cmd_pub.publish(cmd)

                if tick % 5 == 0:
                    feedback.distance_remaining = dist
                    feedback.heading_error = err
                    goal_handle.publish_feedback(feedback)
                if tick % 20 == 0:
                    mode = 'ROTATE' if controller.rotating else 'DRIVE'
                    self.get_logger().info(
                        f'[{gid}] {mode} dist={dist:.2f} err={err:.2f} v={v:.2f} w={w:.2f} odom_age={odom_age:.2f}s')
                tick += 1
                time.sleep(0.05)

            goal_handle.abort()
            result.success = False
            result.message = 'shutdown'
            return result
        except Exception:
            self.get_logger().error(f'[{gid}] error in the control loop:\n{traceback.format_exc()}')
            try:
                goal_handle.abort()
            except Exception:
                pass
            result.success = False
            result.message = 'internal error'
            return result
        finally:
            try:
                self.stop()
            except Exception:
                pass
            with self.lock:
                self.active = False
            self.get_logger().info(f'[{gid}] finished, robot stopped')


def main():
    rclpy.init()
    node = GoToPointServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    except Exception:
        node.get_logger().error(f'node crashed:\n{traceback.format_exc()}')
    try:
        node.stop()
    except Exception:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
