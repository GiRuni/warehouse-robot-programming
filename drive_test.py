#!/usr/bin/env python3
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter


def pose_of(msg):
    p = msg.pose.pose
    q = p.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return p.position.x, p.position.y, math.degrees(yaw)


def angle_diff(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


class DriveTest(Node):
    def __init__(self, secs, lin, ang):
        super().__init__(
            'drive_test',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.secs, self.lin, self.ang = secs, lin, ang
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(Odometry, 'ground_truth/odom', self.on_truth, 10)
        self.create_timer(0.1, self.tick)
        self.odom = None
        self.truth = None
        self.t0 = self.w0 = self.p0 = self.g0 = None
        self.t_stop = self.w_stop = None
        self.done = False

    def on_odom(self, msg):
        self.odom = msg

    def on_truth(self, msg):
        self.truth = msg

    def tick(self):
        t = self.get_clock().now().nanoseconds / 1e9
        if t == 0.0 or self.odom is None:
            return
        if self.t0 is None:
            self.t0, self.w0, self.p0 = t, time.time(), pose_of(self.odom)
            self.g0 = pose_of(self.truth) if self.truth else None
            self.get_logger().info(
                f'Start: lin={self.lin} m/s, ang={self.ang} rad/s for {self.secs} s of SIMULATED time')
        if t - self.t0 < self.secs:
            msg = Twist()
            msg.linear.x = self.lin
            msg.angular.z = self.ang
            self.pub.publish(msg)
        elif self.t_stop is None:
            self.t_stop, self.w_stop = t, time.time()
            self.pub.publish(Twist())
        elif t - self.t_stop < 1.0:
            self.pub.publish(Twist())
        else:
            self.report()
            self.done = True

    def report(self):
        x0, y0, _ = self.p0
        x1, y1, yaw1 = pose_of(self.odom)
        sim = self.t_stop - self.t0
        wall = self.w_stop - self.w0
        print()
        print(f'Tempo simulato: {sim:.1f} s | tempo reale: {wall:.1f} s | RTF stimato: {sim / wall:.2f}')
        print(f'Odometria /odom   : x={x1:.2f} y={y1:.2f} yaw={yaw1:.0f} gradi')
        if self.truth is None:
            print('Posizione reale   : non disponibile (/ground_truth/odom non arriva)')
            return
        gx, gy, gyaw = pose_of(self.truth)
        print(f'Posizione reale   : x={gx:.2f} y={gy:.2f} yaw={gyaw:.0f} gradi')
        dpos = math.hypot(x1 - gx, y1 - gy)
        dyaw = angle_diff(yaw1, gyaw)
        print(f'Errore odometria  : {dpos:.3f} m, {dyaw:.1f} gradi')
        gx0, gy0, _ = self.g0
        print(f'Spostamento reale : {math.hypot(gx - gx0, gy - gy0):.2f} m '
              f'(comandato: {abs(self.lin) * self.secs:.2f} m)')


def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    lin = float(sys.argv[2]) if len(sys.argv) > 2 else 0.3
    ang = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    rclpy.init()
    node = DriveTest(secs, lin, ang)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.pub.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.1)
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
