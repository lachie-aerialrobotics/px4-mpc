#!/usr/bin/env bash
# Launch the full px4-mpc demo in one Windows Terminal window with three tabs:
#   Sim         PX4 SITL + Gazebo x500 + QGroundControl (launch_sim.sh)
#   XRCE Agent  PX4 <-> ROS 2 bridge (run_xrce_agent.sh)
#   MPC         MPC node + RViz (run_mpc.sh)
# Stop everything with stop_mpc_demo.sh.
#
# Usage (from WSL): ~/px4_ws/src/px4-mpc/scripts/launch_mpc_demo.sh [--fly] [--gui] [--speed N] [--model M]
#   --model M  x500 (default) or tricopter_base; see sim_models.sh
#   --joystick start the MPC in joystick mode: fly with QGC's virtual joysticks or a USB
#              joystick set up in QGC (sticks reach the MPC via PX4's manual_control_setpoint)
#   --ground-target  the MPC with the body-line ground-target constraint (mpc_ground_target),
#              flown with the sticks: right stick moves the target circle, yaw turns it
#   --whales [N]  also run whale_sim: N (default 3) simulated whales whose ground masks
#              (/whale/ground_mask) the ground-target circle can lock onto (implies --ground-target).
#              The whales also appear in Gazebo (grey ellipsoids); implies --world sea.
#   --world W  Gazebo world: default, or sea (blue water surface)
#   --fly  arm and switch to Offboard automatically once everything is ready, so the MPC takes
#          off by itself (to ENU (0, 0, 3)). Progress is logged to ~/px4_ws/auto_fly.log.
#   --gui  also show the Gazebo window (by default Gazebo is headless and RViz shows the vehicle).
#   --speed N  run the simulation N times faster than real time (4 keeps the MPC at its 50 Hz).
# Without --fly: arm + switch to Offboard yourself (QGC, or `commander mode offboard` then
# `commander arm` at pxh>). The MPC only sends commands while PX4 is in Offboard mode.

FLY=0; GUI=0; SPEED=1; MODEL=x500; WORLD=; MPC_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --fly) FLY=1; shift ;;
        --joystick) MPC_ARGS+=(trajectory:=joystick); shift ;;
        --ground-target) MPC_ARGS+=(controller:=mpc_ground_target trajectory:=ground_target); shift ;;
        --whales)
            N=3; if [[ "${2:-}" =~ ^[0-9]+$ ]]; then N="$2"; shift; fi; shift
            MPC_ARGS+=(controller:=mpc_ground_target trajectory:=ground_target whales:=true whale_count:=$N)
            WORLD=${WORLD:-sea} ;;
        --world) WORLD="$2"; shift 2 ;;
        --gui) GUI=1; shift ;;
        --speed) SPEED="$2"; shift 2 ;;
        --model) MODEL="$2"; shift 2 ;;
        *) echo "unknown option: $1"; exit 2 ;;
    esac
done

SCRIPTS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
DISTRO="${WSL_DISTRO_NAME:-Ubuntu-22.04}"

# Gazebo runs headless by default: RViz shows the vehicle, and two 3D windows over WSLg made
# its Remote Desktop connection stop responding.
SIM_ARGS=(--headless)
[ $GUI = 1 ] && SIM_ARGS=()
SIM_ARGS+=(--speed "$SPEED" --model "$MODEL")
[ -n "$WORLD" ] && SIM_ARGS+=(--world "$WORLD")
source "$SCRIPTS/sim_models.sh"
MPC_ARGS=($(sim_model_mpc_args "$(sim_model_name "$MODEL")") "${MPC_ARGS[@]}")

# Windows Terminal treats a standalone ";" argument as "next tab". Passed as its own
# argument it reaches wt.exe intact; never embed ";" inside a tab's command.
cd /mnt/c || exit 1
wt.exe -w new --title "Sim" wsl.exe -d "$DISTRO" -- "$SCRIPTS/launch_sim.sh" "${SIM_ARGS[@]}" \
    \; new-tab --title "XRCE Agent" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_xrce_agent.sh" \
    \; new-tab --title "MPC" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_mpc.sh" "${MPC_ARGS[@]}"

if [ $FLY = 1 ]; then
    # Detached, so it keeps going after this launcher (or the terminal that ran it) exits.
    setsid nohup "$SCRIPTS/auto_fly.sh" 180 >"$HOME/px4_ws/auto_fly.log" 2>&1 < /dev/null &
    echo "auto-fly started: the MPC will take off once everything is ready (log: ~/px4_ws/auto_fly.log)"
fi
