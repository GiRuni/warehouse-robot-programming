import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32
from std_srvs.srv import SetBool

PARAMS = {
    'initial_level': 100.0,
    'idle_drain': 0.1,
    'move_drain': 2.0,
    'charge_rate': 5.0,
    'charger_x': 0.0,
    'charger_y': 0.0,
    'charger_radius': 0.4,
}


class BatterySimulator(Node):
    """Battery level in percent. It drains with time and with the distance
    driven. On the charger it does not drain, and it charges only on request."""

    def __init__(self):
        super().__init__('battery_simulator')
        for name, default in PARAMS.items():
            self.declare_parameter(name, default)

        self.level = float(self.get_parameter('initial_level').value)
        self.charging = False
        self.odom = None
        self.last_time = None
        self.alerts = {20.0: False, 10.0: False}
        self.empty_logged = False

        self.pub = self.create_publisher(Float32, 'battery_level', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_service(SetBool, 'set_charging', self.on_set_charging)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(
            f'battery_simulator ready: level {self.level:.1f} %, service /set_charging')

    def on_odom(self, msg):
        self.odom = msg

    def params(self):
        return {name: float(self.get_parameter(name).value) for name in PARAMS}

    def speed(self):
        if self.odom is None:
            return 0.0
        return abs(self.odom.twist.twist.linear.x)

    def on_charger(self):
        if self.odom is None:
            return False
        p = self.params()
        pos = self.odom.pose.pose.position
        dist = math.hypot(pos.x - p['charger_x'], pos.y - p['charger_y'])
        return dist <= p['charger_radius']

    def on_set_charging(self, request, response):
        if request.data:
            if self.charging:
                response.success = True
                response.message = f'already charging, level {self.level:.1f} %'
            elif self.level >= 100.0:
                response.success = False
                response.message = 'battery already full'
            elif not self.on_charger():
                response.success = False
                response.message = 'the robot is not on the charger'
            elif self.speed() > 0.05:
                response.success = False
                response.message = 'the robot is still moving'
            else:
                self.charging = True
                response.success = True
                response.message = f'charging started at {self.level:.1f} %'
                self.get_logger().info(response.message)
        else:
            was_charging = self.charging
            self.charging = False
            response.success = True
            response.message = (f'charging stopped at {self.level:.1f} %' if was_charging
                                else 'was not charging')
            if was_charging:
                self.get_logger().info(response.message)
        return response

    def tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if now <= 0.0:
            return
        if self.last_time is None:
            self.last_time = now
            return
        dt = now - self.last_time
        self.last_time = now

        if 0.0 < dt <= 1.0:
            p = self.params()
            if self.charging:
                if not self.on_charger():
                    self.charging = False
                    self.get_logger().warning('the robot left the charger: charging stopped')
                else:
                    self.level = min(100.0, self.level + p['charge_rate'] * dt)
                    if self.level >= 100.0:
                        self.charging = False
                        self.get_logger().info('battery full: charging stopped')
            elif self.on_charger() and self.speed() <= 0.05:
                pass
            else:
                drain = p['idle_drain'] + p['move_drain'] * self.speed()
                self.level = max(0.0, self.level - drain * dt)
            self.check_alerts()

        msg = Float32()
        msg.data = float(self.level)
        self.pub.publish(msg)

    def check_alerts(self):
        for threshold in self.alerts:
            if self.level < threshold and not self.alerts[threshold]:
                self.alerts[threshold] = True
                self.get_logger().warning(f'battery below {threshold:.0f} % ({self.level:.1f} %)')
            elif self.level >= threshold:
                self.alerts[threshold] = False
        if self.level <= 0.0 and not self.empty_logged:
            self.empty_logged = True
            self.get_logger().error('battery EMPTY')
        elif self.level > 0.0:
            self.empty_logged = False


def main():
    rclpy.init()
    node = BatterySimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
