#!/usr/bin/env bash
if ! ros2 action list 2>/dev/null | grep -q '^/go_to_point$'; then
  echo "L'azione /go_to_point non c'e': sono avviati la simulazione e control.launch.py?"
  exit 1
fi

goto() {
  echo
  echo "=== $1: vado a x=$2 y=$3 ==="
  ros2 action send_goal /go_to_point warehouse_interfaces/action/GoToPoint "{x: $2, y: $3}"
  echo "Posizione raggiunta (odom):"
  ros2 topic echo /odom --once --field pose.pose.position 2>/dev/null | head -2
}

goto "stazione A" 3.0 2.0
goto "stazione B" 3.0 -2.0
goto "stazione C" 6.0 0.0
goto "charger" 0.0 0.0
