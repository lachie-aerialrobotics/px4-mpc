#!/usr/bin/env bash
# Launch the full px4-mpc demo in one Windows Terminal window with three tabs:
#   Sim         PX4 SITL + Gazebo x500 + QGroundControl (launch_sim.sh)
#   XRCE Agent  PX4 <-> ROS 2 bridge (run_xrce_agent.sh)
#   MPC         MPC node + RViz (run_mpc.sh)
# Stop everything with stop_mpc_demo.sh.
#
# Usage (from WSL): ~/px4_ws/src/px4-mpc/scripts/launch_mpc_demo.sh
# Then in the Sim tab (pxh>): `commander takeoff`, wait for it to climb, then `commander mode offboard`
# (or arm + switch to Offboard in QGC). The MPC only sends commands while PX4 is in Offboard mode.

SCRIPTS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
DISTRO="${WSL_DISTRO_NAME:-Ubuntu-22.04}"

# Windows Terminal treats a standalone ";" argument as "next tab". Passed as its own
# argument it reaches wt.exe intact; never embed ";" inside a tab's command.
cd /mnt/c || exit 1
# Gazebo runs headless: RViz shows the vehicle, and two 3D windows over WSLg made its
# Remote Desktop connection stop responding. Pass --gui to get the Gazebo window too.
SIM_ARGS=(--headless)
[ "$1" = "--gui" ] && SIM_ARGS=()

wt.exe -w new --title "Sim" wsl.exe -d "$DISTRO" -- "$SCRIPTS/launch_sim.sh" "${SIM_ARGS[@]}" \
    \; new-tab --title "XRCE Agent" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_xrce_agent.sh" \
    \; new-tab --title "MPC" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_mpc.sh"
