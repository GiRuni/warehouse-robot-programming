#!/usr/bin/env bash
MISSING=""

if [ -z "$ROS_DISTRO" ]; then
  echo "ROS non e' caricato in questo terminale."
  echo "Esegui: source /opt/ros/lyrical/setup.bash   e rilancia lo script."
  exit 1
fi
echo "ROS_DISTRO = $ROS_DISTRO"
echo "Ubuntu     = $(lsb_release -ds 2>/dev/null)"
echo

for cmd in colcon gz rviz2; do
  if command -v "$cmd" > /dev/null 2>&1; then
    echo "[OK]     comando: $cmd"
  else
    echo "[MANCA]  comando: $cmd"
    MISSING="$MISSING $cmd"
  fi
done

APT=""
for pkg in ros_gz_sim ros_gz_bridge robot_state_publisher rviz2 tf2_tools rqt_graph; do
  if ros2 pkg prefix "$pkg" > /dev/null 2>&1; then
    echo "[OK]     pacchetto ROS: $pkg"
  else
    echo "[MANCA]  pacchetto ROS: $pkg"
    APT="$APT ros-$ROS_DISTRO-${pkg//_/-}"
  fi
done

echo
if [ -n "$APT" ]; then
  echo "Per installare i pacchetti mancanti:"
  echo "  sudo apt install$APT"
fi
if echo "$MISSING" | grep -q colcon; then
  echo "Per colcon: sudo apt install python3-colcon-common-extensions"
fi
if [ -z "$APT" ] && [ -z "$MISSING" ]; then
  echo "Ambiente completo."
fi
