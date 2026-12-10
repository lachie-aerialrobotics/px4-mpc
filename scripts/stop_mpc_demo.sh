#!/usr/bin/env bash
# Stop everything launch_mpc_demo.sh started: MPC + RViz, XRCE agent, PX4 + Gazebo.
# QGroundControl is left open (close it with: taskkill.exe /F /IM QGroundControl.exe).

PX4_BIN="$HOME/px4_ws/PX4-Autopilot-AAM/build/px4_sitl_default/bin"

# MPC launch (SIGINT lets ros2 launch shut its nodes and RViz down cleanly).
pkill -INT -f "[r]os2 launch px4_mpc" 2>/dev/null
pkill -f "[M]icroXRCEAgent udp4" 2>/dev/null
# PX4: launch_sim.sh then stops Gazebo and closes its tab.
"$PX4_BIN/px4-shutdown" >/dev/null 2>&1

for _ in $(seq 1 15); do
    pgrep -f "[r]os2 launch px4_mpc|[r]viz2|[M]icroXRCEAgent|[g]z sim|[b]in/px4$" >/dev/null || { echo "demo stopped"; exit 0; }
    sleep 1
done
# Anything still running after 15 s gets a firmer stop.
pkill -f "[r]viz2|[m]pc_quadrotor|[p]x4_mpc/mpc_ground_target|[p]x4_mpc/whale_sim|[r]viz_pos_marker|[v]isualizer|[g]z_clock_bridge|[g]z sim" 2>/dev/null
pkill -x px4 2>/dev/null
sleep 2
pgrep -af "[r]os2 launch px4_mpc|[r]viz2|[M]icroXRCEAgent|[g]z sim|[b]in/px4$" || echo "demo stopped"
