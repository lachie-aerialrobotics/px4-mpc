#!/usr/bin/env bash
# Sim status board (px4_mpc sim_status): the demo window's first tab. Waits for nothing: every
# section shows "not running" until its source appears. Dart log: ~/px4_ws/dart_log.csv.
source /opt/ros/humble/setup.bash
source "$HOME/px4_ws/install/setup.bash"
[ -f "$HOME/remora_ws/install/setup.bash" ] && source "$HOME/remora_ws/install/setup.bash"  # remora_msgs (HUD)
export GZ_IP=127.0.0.1   # same gz-transport interface as PX4's Gazebo
# $2: loading stages to expect (see sim_status.py), $3: start altitude
ros2 run px4_mpc sim_status --ros-args -p world:="${1:-sea}" -p expect:="${2:-}" \
    -p start_alt:="${3:-20}" 2>"$HOME/px4_ws/sim_status.err"
exit 0
