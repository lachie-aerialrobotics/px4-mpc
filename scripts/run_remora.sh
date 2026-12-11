#!/usr/bin/env bash
# Run remora (REMORA-AAD/remora, ~/remora_ws) against the simulation: MAVROS on PX4 SITL,
# gimbal_node + camera_node_sim on the simulated SIYI, drone pose, projectile and HUD nodes
# (remora_targeting remora_sim_launch.py). Used by launch_mpc_demo.sh --real.
# Needs the SIYI address on the loopback: sudo ip addr add 192.168.144.25/32 dev lo

source /opt/ros/humble/setup.bash
source "$HOME/px4_ws/install/setup.bash"
source "$HOME/remora_ws/install/setup.bash"

ros2 launch remora_targeting remora_sim_launch.py "$@"
exit 0
