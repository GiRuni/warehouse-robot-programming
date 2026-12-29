#!/usr/bin/env bash
if ! ros2 pkg prefix warehouse_interfaces > /dev/null 2>&1; then
  echo "warehouse_interfaces non trovato: hai fatto 'colcon build' e 'source install/setup.bash'?"
  exit 1
fi

echo "=== Interfacce del pacchetto ==="
ros2 interface package warehouse_interfaces
echo

for t in msg/RobotStatus msg/OrderStatus srv/SubmitOrder srv/CancelOrder action/GoToPoint; do
  echo "=== warehouse_interfaces/$t ==="
  ros2 interface show warehouse_interfaces/$t
  echo
done

echo "=== Import da Python ==="
python3 - << 'PY'
from warehouse_interfaces.msg import RobotStatus, OrderStatus
from warehouse_interfaces.srv import SubmitOrder, CancelOrder
from warehouse_interfaces.action import GoToPoint

s = RobotStatus()
s.state = RobotStatus.CHARGING
s.battery_level = 87.5
o = OrderStatus()
o.status = OrderStatus.DELIVERED
req = SubmitOrder.Request()
req.pickup_station = 'A'
req.dropoff_station = 'C'
goal = GoToPoint.Goal()
goal.x = 3.0
print('RobotStatus.CHARGING =', RobotStatus.CHARGING, '| battery =', s.battery_level)
print('OrderStatus.DELIVERED =', OrderStatus.DELIVERED)
print('SubmitOrder:', req.pickup_station, '->', req.dropoff_station)
print('GoToPoint goal x =', goal.x)
print('Import OK')
PY
