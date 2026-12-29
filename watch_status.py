#!/usr/bin/env python3
import math
import time

import rclpy
from rclpy.node import Node
from warehouse_interfaces.msg import OrderStatus, RobotStatus

STATES = {
    RobotStatus.IDLE: 'IDLE',
    RobotStatus.TO_PICKUP: 'TO_PICKUP',
    RobotStatus.LOADING: 'LOADING',
    RobotStatus.TO_DROPOFF: 'TO_DROPOFF',
    RobotStatus.UNLOADING: 'UNLOADING',
    RobotStatus.TO_CHARGER: 'TO_CHARGER',
    RobotStatus.CHARGING: 'CHARGING',
}
ORDER_STATES = {
    OrderStatus.QUEUED: 'QUEUED',
    OrderStatus.IN_PROGRESS: 'IN_PROGRESS',
    OrderStatus.DELIVERED: 'DELIVERED',
    OrderStatus.CANCELLED: 'CANCELLED',
    OrderStatus.FAILED: 'FAILED',
}


class Watch(Node):
    def __init__(self):
        super().__init__('watch_status')
        self.create_subscription(RobotStatus, 'robot_status', self.on_robot, 10)
        self.create_subscription(OrderStatus, 'order_status', self.on_order, 10)
        self.last_print = 0.0
        self.last_state = None
        print('In ascolto su /robot_status e /order_status (Ctrl+C per uscire)')

    def on_robot(self, m):
        now = time.monotonic()
        if m.state == self.last_state and now - self.last_print < 1.0:
            return
        self.last_state, self.last_print = m.state, now
        battery = f'{m.battery_level:5.1f} %' if m.battery_level >= 0.0 else '  n/d  '
        order = f'ordine {m.current_order_id}' if m.current_order_id >= 0 else 'nessun ordine'
        print(f'[ROBOT ] {STATES.get(m.state, m.state):<10} | batteria {battery} | '
              f'pos ({m.x:5.2f}, {m.y:5.2f}) yaw {math.degrees(m.yaw):4.0f} | {order} | in coda: {m.queue_length}')

    def on_order(self, m):
        print(f'[ORDINE] #{m.order_id} {m.pickup_station} -> {m.dropoff_station} '
              f'| {ORDER_STATES.get(m.status, m.status)} | {m.info}')


def main():
    rclpy.init()
    node = Watch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
