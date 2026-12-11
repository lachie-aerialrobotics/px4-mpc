#!/usr/bin/env bash
# Launch the full px4-mpc demo in one Windows Terminal window with three tabs:
#   Sim         PX4 SITL + Gazebo x500 + QGroundControl (launch_sim.sh)
#   XRCE Agent  PX4 <-> ROS 2 bridge (run_xrce_agent.sh)
#   MPC         MPC node + RViz (run_mpc.sh)
# Stop everything with stop_mpc_demo.sh.
#
# Usage (from WSL): ~/px4_ws/src/px4-mpc/scripts/launch_mpc_demo.sh [--fly] [--gui] [--speed N] [--model M]
#   --model M  x500 (default), x500_gimbal, x500_siyi or tricopter_base; see sim_models.sh
#   --joystick start the MPC in joystick mode: fly with QGC's virtual joysticks or a USB
#              joystick set up in QGC (sticks reach the MPC via PX4's manual_control_setpoint)
#   --ground-target  the MPC with the body-line ground-target constraint (mpc_ground_target),
#              flown with the sticks: right stick moves the target circle, yaw turns it
#   --whales [N]  also run whale_sim: N (default 6) simulated whales whose ground masks
#              (/whale/ground_mask) the ground-target circle can lock onto (implies --ground-target).
#              The whales also appear in Gazebo (3D whales); implies --world sea and, unless
#              --model is given, --model x500_siyi (remora drone: SIYI-like gimbal camera, pitch
#              steered from RC aux1, shown in RViz and streamed to QGC: UDP h.264, port 5600).
#   --real     the real remora drone as flown today, as a check of that setup: no MPC, PX4 flies
#              in Position mode from the sticks (QGC virtual joystick or a USB joystick; the gimbal
#              pitch on Aux 1). Implies --model x500_siyi --world sea, and adds a 4th tab, remora
#              (run_remora.sh): MAVROS + remora's nodes against the simulated SIYI, with the
#              targeting overlay streamed to QGC (UDP h.264, port 5600, like the Herelink) in
#              place of the plain Gazebo camera. Add --whales for whales to aim at.
#              Needs: sudo ip addr add 192.168.144.25/32 dev lo (the SIYI's address, once per WSL boot).
#   --world W  Gazebo world: default, or sea (blue water surface)
#   --fly  arm and switch to Offboard automatically once everything is ready, so the MPC takes
#          off by itself (to ENU (0, 0, 3)). With --real: take off (PX4 Takeoff mode), then switch
#          to Position mode. Progress is logged to ~/px4_ws/auto_fly.log.
#   --gui  also show the Gazebo window (by default Gazebo is headless and RViz shows the vehicle).
#   --no-rviz  don't open RViz or rqt_reconfigure (use with --gui: one 3D window keeps WSLg responsive).
#   --no-rqt   don't open rqt_reconfigure.
#   --speed N  run the simulation N times faster than real time (4 keeps the MPC at its 50 Hz).
# Without --fly: arm + switch to Offboard yourself (QGC, or `commander mode offboard` then
# `commander arm` at pxh>). The MPC only sends commands while PX4 is in Offboard mode.

FLY=0; GUI=0; SPEED=1; MODEL=; WHALES=0; WORLD=; REAL=0; MPC_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --fly) FLY=1; shift ;;
        --joystick) MPC_ARGS+=(trajectory:=joystick); shift ;;
        --ground-target) MPC_ARGS+=(controller:=mpc_ground_target trajectory:=ground_target); shift ;;
        --whales)
            N=6; if [[ "${2:-}" =~ ^[0-9]+$ ]]; then N="$2"; shift; fi; shift
            MPC_ARGS+=(controller:=mpc_ground_target trajectory:=ground_target whales:=true whale_count:=$N)
            WHALES=1; WORLD=${WORLD:-sea} ;;
        --real) REAL=1; WORLD=${WORLD:-sea}; MODEL=${MODEL:-x500_siyi}; shift ;;
        --world) WORLD="$2"; shift 2 ;;
        --gui) GUI=1; shift ;;
        --no-rviz) MPC_ARGS+=(rviz:=false); shift ;;
        --no-rqt) MPC_ARGS+=(reconfigure:=false); shift ;;
        --speed) SPEED="$2"; shift 2 ;;
        --model) MODEL="$2"; shift 2 ;;
        *) echo "unknown option: $1"; exit 2 ;;
    esac
done

if [ -z "$MODEL" ]; then
    MODEL=x500; [ $WHALES = 1 ] && MODEL=x500_siyi
fi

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
CAMERA_TOPIC="$(sim_model_camera_topic "$(sim_model_name "$MODEL")" "${WORLD:-default}")"
[ -n "$CAMERA_TOPIC" ] && MPC_ARGS+=(camera_topic:="$CAMERA_TOPIC")
[ "$WORLD" = sea ] && MPC_ARGS+=(sea_lighting:=true)   # moving sun, clouds, glare
NODES_TAB="MPC"
if [ $REAL = 1 ]; then
    # No MPC: the other sim nodes (siyi_sim, whale_sim, clock, camera bridge, RViz) still run.
    MPC_ARGS+=(controller:=none reconfigure:=false)
    NODES_TAB="Sim nodes"
    SIM_ARGS+=(--no-video)   # QGC's port 5600 gets remora's overlay stream instead
    if ! ip -4 addr show dev lo | grep -q '192\.168\.144\.25/'; then
        echo "The simulated SIYI needs its address on the loopback first:"
        echo "    sudo ip addr add 192.168.144.25/32 dev lo"
        exit 1
    fi
fi

# Windows Terminal treats a standalone ";" argument as "next tab". Passed as its own
# argument it reaches wt.exe intact; never embed ";" inside a tab's command.
cd /mnt/c || exit 1
REMORA_TAB=()
[ $REAL = 1 ] && REMORA_TAB=(\; new-tab --title "remora" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_remora.sh")
wt.exe -w new --title "Sim" wsl.exe -d "$DISTRO" -- "$SCRIPTS/launch_sim.sh" "${SIM_ARGS[@]}" \
    \; new-tab --title "XRCE Agent" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_xrce_agent.sh" \
    \; new-tab --title "$NODES_TAB" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_mpc.sh" "${MPC_ARGS[@]}" \
    "${REMORA_TAB[@]}"

if [ $FLY = 1 ]; then
    # Detached, so it keeps going after this launcher (or the terminal that ran it) exits.
    FLY_ARGS=(180); [ $REAL = 1 ] && FLY_ARGS=(--position 180)
    setsid nohup "$SCRIPTS/auto_fly.sh" "${FLY_ARGS[@]}" >"$HOME/px4_ws/auto_fly.log" 2>&1 < /dev/null &
    echo "auto-fly started: takes off once everything is ready (log: ~/px4_ws/auto_fly.log)"
fi
