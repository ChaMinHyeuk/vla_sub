#!/usr/bin/env bash
set -euo pipefail

X="${1:-2.0}"
Y="${2:-2.0}"
W="${3:-1.0}"

# ROS setup scripts may reference unset vars; relax nounset only while sourcing.
set +u
source /opt/ros/humble/setup.bash
source /home/cmh/projects/SpotATS_ws~/phyAI_ws/install/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: $X, y: $Y, z: 0.0}, orientation: {w: $W}}}}"
