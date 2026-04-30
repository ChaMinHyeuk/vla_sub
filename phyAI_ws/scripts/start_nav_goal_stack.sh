#!/usr/bin/env bash
set -euo pipefail

WORKSPACE="/home/cmh/projects/SpotATS_ws~"
PROJECT_DIR="$WORKSPACE/Spot_IsaacSim/Main/Spot_Proj"
ROS_WS="$WORKSPACE/phyAI_ws"
PID_DIR="$ROS_WS/.run"
LOG_DIR="$ROS_WS/.logs"
STOP_SCRIPT="$ROS_WS/scripts/stop_nav_goal_stack.sh"

mkdir -p "$PID_DIR" "$LOG_DIR"

start_bg() {
  local name="$1"
  local cmd="$2"
  local pid_file="$PID_DIR/${name}.pid"
  local log_file="$LOG_DIR/${name}.log"

  if [[ -f "$pid_file" ]] && kill -0 "$(cat "$pid_file")" 2>/dev/null; then
    local old_pid
    old_pid="$(cat "$pid_file")"
    echo "[restart] $name already running (pid $old_pid)"
    kill "$old_pid" 2>/dev/null || true
    sleep 1
    kill -9 "$old_pid" 2>/dev/null || true
    rm -f "$pid_file"
  fi

  echo "[start] $name"
  nohup bash -lc "$cmd" >"$log_file" 2>&1 &
  echo $! >"$pid_file"
}

wait_topic() {
  local topic="$1"
  local timeout_s="$2"
  local start_t
  start_t=$(date +%s)

  while true; do
    if env -i HOME="$HOME" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
      bash -lc "source /opt/ros/humble/setup.bash && export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && ros2 topic list | grep -qx '$topic'"; then
      echo "[ok] topic up: $topic"
      return 0
    fi

    if (( $(date +%s) - start_t >= timeout_s )); then
      echo "[warn] timeout waiting for topic: $topic"
      return 1
    fi
    sleep 1
  done
}

read_clock_seconds() {
  env -i HOME="$HOME" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
    bash -lc "source /opt/ros/humble/setup.bash && export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && timeout 5s ros2 topic echo /clock --once" 2>/dev/null \
    | awk '
        /^[[:space:]]*sec:/ { sec=$2 }
        /^[[:space:]]*nanosec:/ { nsec=$2 }
        END {
          if (sec != "") {
            if (nsec == "") nsec = 0
            printf "%d.%09d\n", sec, nsec
          }
        }
      '
}

wait_clock_stable() {
  local timeout_s="$1"
  local start_t
  local prev=""
  start_t=$(date +%s)

  wait_topic "/clock" "$timeout_s" || return 1

  while true; do
    local cur
    cur="$(read_clock_seconds)"
    if [[ -n "$cur" ]]; then
      if [[ -n "$prev" ]] && awk -v a="$cur" -v b="$prev" 'BEGIN { exit !(a > b) }'; then
        echo "[ok] clock advancing: $prev -> $cur"
        return 0
      fi
      prev="$cur"
    fi

    if (( $(date +%s) - start_t >= timeout_s )); then
      echo "[warn] timeout waiting for stable /clock"
      return 1
    fi
    sleep 1
  done
}

ros_env_cmd() {
  env -i HOME="$HOME" PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}" \
    bash -lc "source /opt/ros/humble/setup.bash && source $ROS_WS/install/setup.bash && export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && $1"
}

wait_node() {
  local node="$1"
  local timeout_s="$2"
  local start_t
  start_t=$(date +%s)

  while true; do
    if ros_env_cmd "ros2 node list | grep -qx '$node'"; then
      echo "[ok] node up: $node"
      return 0
    fi

    if (( $(date +%s) - start_t >= timeout_s )); then
      echo "[warn] timeout waiting for node: $node"
      return 1
    fi
    sleep 1
  done
}

get_lifecycle_state() {
  local node="$1"
  ros_env_cmd "ros2 lifecycle get $node 2>/dev/null | awk '{print \$1}'" 2>/dev/null || true
}

ensure_lifecycle_active() {
  local node="$1"
  local timeout_s="$2"
  local start_t
  start_t=$(date +%s)

  wait_node "$node" "$timeout_s" || return 1

  while true; do
    local state
    state="$(get_lifecycle_state "$node")"

    case "$state" in
      active)
        echo "[ok] lifecycle active: $node"
        return 0
        ;;
      unconfigured)
        echo "[fix] configuring $node"
        ros_env_cmd "ros2 lifecycle set $node configure" >/dev/null 2>&1 || true
        ;;
      inactive)
        echo "[fix] activating $node"
        ros_env_cmd "ros2 lifecycle set $node activate" >/dev/null 2>&1 || true
        ;;
      finalized)
        echo "[warn] lifecycle finalized: $node"
        return 1
        ;;
      *)
        :
        ;;
    esac

    if (( $(date +%s) - start_t >= timeout_s )); then
      echo "[warn] timeout waiting for lifecycle active: $node (last state: ${state:-unknown})"
      return 1
    fi
    sleep 2
  done
}

ensure_navigation_stack_active() {
  local nodes=(
    /controller_server
    /smoother_server
    /planner_server
    /behavior_server
    /bt_navigator
    /waypoint_follower
    /velocity_smoother
  )

  for node in "${nodes[@]}"; do
    ensure_lifecycle_active "$node" 45 || true
  done
}

ISAAC_CMD="source /home/cmh/miniconda3/etc/profile.d/conda.sh && conda activate env_isaaclab && export ISAAC_PATH=/home/cmh/miniconda3/envs/env_isaaclab/lib/python3.11/site-packages/isaacsim && export PYTHONPATH=\$ISAAC_PATH:\$PYTHONPATH && export ROS_DISTRO=humble && export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && export LD_LIBRARY_PATH=\$LD_LIBRARY_PATH:/home/cmh/miniconda3/envs/env_isaaclab/lib/python3.11/site-packages/isaacsim/exts/isaacsim.ros2.bridge/humble/lib && cd $PROJECT_DIR && python main.py"

LOCALIZATION_CMD="env -i HOME=\$HOME PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin DISPLAY=\$DISPLAY XAUTHORITY=\$XAUTHORITY bash -lc 'source /opt/ros/humble/setup.bash && source $ROS_WS/install/setup.bash && export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && ros2 launch nav2_bringup localization_launch.py map:=$ROS_WS/map2.yaml params_file:=$ROS_WS/nav2_localization_params.yaml use_sim_time:=true autostart:=true'"

NAVIGATION_CMD="env -i HOME=\$HOME PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin DISPLAY=\$DISPLAY XAUTHORITY=\$XAUTHORITY bash -lc 'source /opt/ros/humble/setup.bash && source $ROS_WS/install/setup.bash && export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && ros2 launch nav2_bringup navigation_launch.py map:=$ROS_WS/map2.yaml params_file:=$ROS_WS/nav2_params.yaml use_sim_time:=true autostart:=true'"

RVIZ_CMD="env -i HOME=\$HOME PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin DISPLAY=\$DISPLAY XAUTHORITY=\$XAUTHORITY bash -lc 'source /opt/ros/humble/setup.bash && export RMW_IMPLEMENTATION=rmw_fastrtps_cpp && rviz2 -d $ROS_WS/spot_ats.rviz --ros-args -p use_sim_time:=true'"

if [[ -x "$STOP_SCRIPT" ]]; then
  "$STOP_SCRIPT" >/dev/null 2>&1 || true
fi

start_bg "isaac" "$ISAAC_CMD"
wait_clock_stable 60 || true

start_bg "localization" "$LOCALIZATION_CMD"
wait_topic "/map" 30 || true

start_bg "navigation" "$NAVIGATION_CMD"
wait_topic "/cmd_vel" 30 || true
ensure_navigation_stack_active

if [[ "${1:-}" != "--no-rviz" ]]; then
  start_bg "rviz" "$RVIZ_CMD"
fi

echo

echo "Started. Logs: $LOG_DIR"
echo "Send goal example: $ROS_WS/scripts/send_nav_goal.sh 2.0 2.0 1.0"
