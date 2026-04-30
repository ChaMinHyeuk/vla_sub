#!/usr/bin/env bash
set -euo pipefail

ROS_WS="/home/cmh/projects/SpotATS_ws~/phyAI_ws"
PID_DIR="$ROS_WS/.run"

stop_one() {
  local name="$1"
  local pid_file="$PID_DIR/${name}.pid"

  if [[ -f "$pid_file" ]]; then
    local pid
    pid="$(cat "$pid_file")"
    if kill -0 "$pid" 2>/dev/null; then
      echo "[stop] $name (pid $pid)"
      kill "$pid" || true
      sleep 1
      kill -9 "$pid" 2>/dev/null || true
    fi
    rm -f "$pid_file"
  else
    echo "[skip] $name pid file not found"
  fi
}

stop_one rviz
stop_one navigation
stop_one localization
stop_one isaac

# Fallback cleanup: kill stale processes that were started outside pid management.
pkill -f "Spot_IsaacSim/Main/Spot_Proj.*python main.py" 2>/dev/null || true
pkill -f "ros2 launch nav2_bringup localization_launch.py" 2>/dev/null || true
pkill -f "ros2 launch nav2_bringup navigation_launch.py" 2>/dev/null || true
pkill -f "rviz2 -d /home/cmh/projects/SpotATS_ws~/phyAI_ws/spot_ats.rviz" 2>/dev/null || true
pkill -f "/opt/ros/.*/lib/nav2_amcl/amcl|/opt/ros/.*/lib/nav2_map_server/map_server|/opt/ros/.*/lib/nav2_lifecycle_manager/lifecycle_manager|/opt/ros/.*/lib/nav2_controller/controller_server|/opt/ros/.*/lib/nav2_planner/planner_server|/opt/ros/.*/lib/nav2_bt_navigator/bt_navigator|/opt/ros/.*/lib/nav2_behaviors/behavior_server|/opt/ros/.*/lib/nav2_smoother/smoother_server|/opt/ros/.*/lib/nav2_waypoint_follower/waypoint_follower|/opt/ros/.*/lib/nav2_velocity_smoother/velocity_smoother" 2>/dev/null || true

# Give ROS graph a short moment to drop dead publishers/subscribers.
sleep 1

echo "Stopped managed processes."
