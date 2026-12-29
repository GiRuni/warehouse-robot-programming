import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from warehouse_interfaces.msg import RobotStatus

STATES = {
    RobotStatus.IDLE: 'IDLE',
    RobotStatus.TO_PICKUP: 'TO_PICKUP',
    RobotStatus.LOADING: 'LOADING',
    RobotStatus.TO_DROPOFF: 'TO_DROPOFF',
    RobotStatus.UNLOADING: 'UNLOADING',
    RobotStatus.TO_CHARGER: 'TO_CHARGER',
    RobotStatus.CHARGING: 'CHARGING',
}

COLORS = {
    'charger': (0.20, 0.70, 0.30),
    'A': (0.20, 0.40, 0.90),
    'B': (0.95, 0.65, 0.25),
    'C': (0.60, 0.30, 0.80),
}
DEFAULT_COLOR = (0.6, 0.6, 0.6)


class RvizMarkers(Node):
    """Draws the stations and a label above the robot, for RViz."""

    def __init__(self):
        super().__init__('rviz_markers')
        self.declare_parameter('station_names', ['charger', 'A', 'B', 'C'])
        self.declare_parameter('station_x', [0.0, 3.0, 3.0, 6.0])
        self.declare_parameter('station_y', [0.0, 2.0, -2.0, 0.0])
        names = list(self.get_parameter('station_names').value)
        xs = list(self.get_parameter('station_x').value)
        ys = list(self.get_parameter('station_y').value)
        if not (len(names) == len(xs) == len(ys)):
            raise ValueError('station_names, station_x and station_y must have the same length')
        self.stations = list(zip(names, xs, ys))

        self.pub = self.create_publisher(MarkerArray, 'warehouse_markers', 10)
        self.create_subscription(RobotStatus, 'robot_status', self.on_status, 10)
        self.create_timer(1.0, self.publish_stations)
        self.get_logger().info(f'rviz_markers ready: topic /warehouse_markers, {len(names)} stations')

    def new_marker(self, ns, marker_id, marker_type, x, y, z):
        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.ns = ns
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = float(z)
        marker.pose.orientation.w = 1.0
        return marker

    def publish_stations(self):
        array = MarkerArray()
        for i, (name, x, y) in enumerate(self.stations):
            r, g, b = COLORS.get(name, DEFAULT_COLOR)
            disc = self.new_marker('station_disc', i, Marker.CYLINDER, x, y, 0.01)
            disc.scale.x = 0.7
            disc.scale.y = 0.7
            disc.scale.z = 0.02
            disc.color.r, disc.color.g, disc.color.b, disc.color.a = r, g, b, 0.9
            array.markers.append(disc)

            label = self.new_marker('station_name', i, Marker.TEXT_VIEW_FACING, x, y, 0.35)
            label.scale.z = 0.25
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = name
            array.markers.append(label)
        self.pub.publish(array)

    def on_status(self, status):
        battery = f'{status.battery_level:.0f} %' if status.battery_level >= 0.0 else 'n/a'
        order = f'order {status.current_order_id}' if status.current_order_id >= 0 else 'no order'
        label = self.new_marker('robot_label', 0, Marker.TEXT_VIEW_FACING,
                                status.x, status.y, 0.6)
        label.scale.z = 0.2
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        label.text = (f'{STATES.get(status.state, "?")} | {battery} | {order}'
                      f' | queue {status.queue_length}')
        array = MarkerArray()
        array.markers.append(label)
        self.pub.publish(array)


def main():
    rclpy.init()
    node = RvizMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
