#!/usr/bin/env bash
# Stop everything launch_mpc_demo.sh started: MPC + RViz, remora (--real), XRCE agent, PX4 + Gazebo.
# QGroundControl is left open (close it with: taskkill.exe /F /IM QGroundControl.exe).

PX4_BIN="${PX4_DIR:-$HOME/px4_ws/PX4-remora-wt}/build/px4_sitl_default/bin"

# MPC launch (SIGINT lets ros2 launch shut its nodes and RViz down cleanly).
pkill -INT -f "[r]os2 launch px4_mpc" 2>/dev/null
# run_remora.sh first: its retry loop would otherwise start remora again as its camera goes away
pkill -f "[s]cripts/run_remora.sh" 2>/dev/null
pkill -INT -f "[r]os2 launch remora_targeting" 2>/dev/null
pkill -f "[M]icroXRCEAgent udp4" 2>/dev/null
pkill -INT -f "[p]x4_mpc/sim_status" 2>/dev/null
# Herelink bridge (Windows, started by launch_mpc_demo.sh --herelink).
PIDF="$HOME/px4_ws/.herelink_bridge.pid"
if [ -s "$PIDF" ]; then
    taskkill.exe /F /T /PID "$(cat "$PIDF")" >/dev/null 2>&1
    rm -f "$PIDF"
fi
# PX4: launch_sim.sh then stops Gazebo and closes its tab.
"$PX4_BIN/px4-shutdown" >/dev/null 2>&1

for _ in $(seq 1 15); do
    pgrep -f "[r]os2 launch px4_mpc|[r]os2 launch remora_targeting|[r]viz2|[M]icroXRCEAgent|[g]z sim|[b]in/px4$" >/dev/null || { echo "demo stopped"; exit 0; }
    sleep 1
done
# Anything still running after 15 s gets a firmer stop.
pkill -f "[r]viz2|[m]pc_quadrotor|[p]x4_mpc/mpc_ground_target|[p]x4_mpc/whale_sim|[p]x4_mpc/siyi_sim|[p]x4_mpc/sea_lighting|[p]x4_mpc/herelink_rc|[r]viz_pos_marker|[v]isualizer|[g]z_clock_bridge|[g]z sim" 2>/dev/null
pkill -x px4 2>/dev/null
pkill -x mavros_node 2>/dev/null
pkill -f "[r]emora_targeting/(camera_node_sim|gimbal_node|drone_pose_node|projectile_node|hud_node)" 2>/dev/null
sleep 3
# Gazebo can ignore SIGTERM while busy; a leftover server would be reused by the next launch.
pkill -9 -f "[g]z sim" 2>/dev/null
pkill -9 -x px4 2>/dev/null
sleep 1
pgrep -af "[r]os2 launch px4_mpc|[r]os2 launch remora_targeting|[r]viz2|[M]icroXRCEAgent|[g]z sim|[b]in/px4$" || echo "demo stopped"
