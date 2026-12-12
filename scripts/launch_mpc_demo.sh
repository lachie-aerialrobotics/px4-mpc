#!/usr/bin/env bash
# Launch the full px4-mpc demo in one Windows Terminal window with three tabs:
#   Sim         PX4 SITL + Gazebo x500 (+ QGroundControl with --qgc) (launch_sim.sh)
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
#   --whales [N]  also run whale_sim: N (default 4) adult whales (plus 2 calves) whose ground masks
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
#   --herelink fly with a Herelink controller over Wi-Fi: set it to dual control, secondary, with this
#              PC (Wi-Fi IP) as the main. scripts/herelink_bridge.py runs on Windows (advertises the PC,
#              forwards its RC to WSL; log %TEMP%\herelink_bridge.log), herelink_rc sends the sticks and
#              switches to PX4 as RC with the real remora drone's RC parameters
#              (px4_mpc/config/remora_rc.params: flight mode ch6, kill ch7, return ch8), and the gimbal
#              wheel steers the SIYI's pitch. herelink_rc also opens PX4 telemetry to the Herelink's QGC
#              (vehicle on its screen, its buttons such as toggle arm) and, with --real, relays remora's
#              overlay to it (Herelink QGC video source: UDP h.264, port 5600). Best with --real.
#   --world W  Gazebo world: default, or sea (blue water surface)
#   --fly  arm and switch to Offboard automatically once everything is ready, so the MPC takes
#          off by itself (to ENU (0, 0, 3)). With --real: take off (PX4 Takeoff mode), then switch
#          to Position mode. Progress is logged to ~/px4_ws/auto_fly.log.
#   --start-alt H  with --real --fly: the takeoff goes to H m (default 20), and with --herelink the
#          Herelink gets no telemetry or video until the drone hovers there, so the pilot picks it
#          up already flying (no boot warnings, no takeoff from the sea surface).
#   --gui  also show the Gazebo window (by default Gazebo is headless and RViz shows the vehicle).
#   --qgc  also open QGroundControl on Windows (not by default).
#   --no-rviz  don't open RViz or rqt_reconfigure (use with --gui: one 3D window keeps WSLg responsive).
#   --no-rqt   don't open rqt_reconfigure.
#   --no-status  no status board (otherwise the window's first tab: sim time, frame rates,
#              vehicle, controller, whales, dart hits and misses; log ~/px4_ws/dart_log.csv).
#   --speed N  run the simulation N times faster than real time (4 keeps the MPC at its 50 Hz).
# Without --fly: arm + switch to Offboard yourself (QGC, or `commander mode offboard` then
# `commander arm` at pxh>). The MPC only sends commands while PX4 is in Offboard mode.

FLY=0; START_ALT=20; GUI=0; QGC=0; SPEED=1; MODEL=; WHALES=0; WORLD=; REAL=0; HERELINK=0; MPC_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --fly) FLY=1; shift ;;
        --start-alt) START_ALT="$2"; shift 2 ;;
        --joystick) MPC_ARGS+=(trajectory:=joystick); shift ;;
        --ground-target) MPC_ARGS+=(controller:=mpc_ground_target trajectory:=ground_target); shift ;;
        --whales)
            N=4; if [[ "${2:-}" =~ ^[0-9]+$ ]]; then N="$2"; shift; fi; shift
            MPC_ARGS+=(controller:=mpc_ground_target trajectory:=ground_target whales:=true whale_count:=$N)
            WHALES=1; WORLD=${WORLD:-sea} ;;
        --real) REAL=1; WORLD=${WORLD:-sea}; MODEL=${MODEL:-x500_siyi}; shift ;;
        --herelink) HERELINK=1; MPC_ARGS+=(herelink:=true); shift ;;
        --world) WORLD="$2"; shift 2 ;;
        --gui) GUI=1; shift ;;
        --qgc) QGC=1; shift ;;
        --no-rviz) MPC_ARGS+=(rviz:=false); shift ;;
        --no-rqt) MPC_ARGS+=(reconfigure:=false); shift ;;
        --no-status) STATUS=0; shift ;;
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
[ $QGC = 1 ] && SIM_ARGS+=(--qgc)
SIM_ARGS+=(--speed "$SPEED" --model "$MODEL")
[ -n "$WORLD" ] && SIM_ARGS+=(--world "$WORLD")
source "$SCRIPTS/sim_models.sh"
MPC_ARGS=($(sim_model_mpc_args "$(sim_model_name "$MODEL")") "${MPC_ARGS[@]}")
CAMERA_TOPIC="$(sim_model_camera_topic "$(sim_model_name "$MODEL")" "${WORLD:-default}")"
[ -n "$CAMERA_TOPIC" ] && MPC_ARGS+=(camera_topic:="$CAMERA_TOPIC")
[ "$WORLD" = sea ] && MPC_ARGS+=(sea_lighting:=true)   # random sun and clouds per run, glare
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

if [ $HERELINK = 1 ]; then
    # The bridge runs on Windows (WSL's NAT can't receive from the LAN); it forwards to this WSL.
    WSL_IP="$(hostname -I | awk '{print $1}')"
    WIN_TEMP="$(wslpath "$(cmd.exe /c 'echo %TEMP%' 2>/dev/null | tr -d '\r')")"
    cp "$SCRIPTS/herelink_bridge.py" "$WIN_TEMP/herelink_bridge.py"
    BRIDGE_PID="$(powershell.exe -NoProfile -Command "\$p = Start-Process py -ArgumentList '-3', \"\$env:TEMP\\herelink_bridge.py\", '$WSL_IP', '16666', \"\$env:TEMP\\herelink_bridge.log\" -WindowStyle Hidden -PassThru; \$p.Id" | tr -d '\r')"
    echo "$BRIDGE_PID" > "$HOME/px4_ws/.herelink_bridge.pid"
    echo "Herelink bridge started on Windows (PID $BRIDGE_PID), forwarding to $WSL_IP:16666"
fi

# Windows Terminal treats a standalone ";" argument as "next tab". Passed as its own
# argument it reaches wt.exe intact; never embed ";" inside a tab's command.
# Herelink pick-up in flight: herelink_rc holds telemetry/video until auto_fly creates this file.
READY_FILE="$HOME/px4_ws/.sim_airborne"
rm -f "$READY_FILE"
# whale_sim creates this once its Gazebo models are spawned; the takeoff waits for it
SPAWNED_FILE="$HOME/px4_ws/.whales_spawned"
rm -f "$SPAWNED_FILE"
[ $WHALES = 1 ] && MPC_ARGS+=(whale_spawned_file:="$SPAWNED_FILE")
# sea_ripples (sea world) creates this once its moving-ripple frames are in Gazebo
RIPPLES_FILE="$HOME/px4_ws/.sea_ripples"
rm -f "$RIPPLES_FILE"
[ "$WORLD" = sea ] && MPC_ARGS+=(sea_ripples_file:="$RIPPLES_FILE")
[ $REAL = 1 ] && [ $FLY = 1 ] && [ $HERELINK = 1 ] && MPC_ARGS+=(herelink_ready_file:="$READY_FILE")

cd /mnt/c || exit 1
REMORA_TAB=()
REMORA_ARGS=(); [ $HERELINK = 1 ] && REMORA_ARGS=(--herelink)
[ $REAL = 1 ] && REMORA_TAB=(\; new-tab --title "remora" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_remora.sh" "${REMORA_ARGS[@]}")
# The status board is the first tab, and the one shown (focus-tab at the end).
FIRST=(--title "Sim" wsl.exe -d "$DISTRO" -- "$SCRIPTS/launch_sim.sh" "${SIM_ARGS[@]}")
FOCUS=()
if [ "${STATUS:-1}" = 1 ]; then
    EXPECT=()   # loading stages the status board waits for
    [ $WHALES = 1 ] && EXPECT+=(whales)
    [ "$WORLD" = sea ] && EXPECT+=(ripples)
    [ $REAL = 1 ] && [ $FLY = 1 ] && EXPECT+=(climb)
    [ $REAL = 1 ] && [ $HERELINK = 1 ] && EXPECT+=(video)
    EXPECT_S="$(IFS=,; echo "${EXPECT[*]}")"
    FIRST=(--title "Status" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_status.sh" "${WORLD:-default}"
           "${EXPECT_S:-none}" "$START_ALT"
           \; new-tab "${FIRST[@]}")
    FOCUS=(\; focus-tab -t 0)
fi
wt.exe -w new "${FIRST[@]}" \
    \; new-tab --title "XRCE Agent" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_xrce_agent.sh" \
    \; new-tab --title "$NODES_TAB" wsl.exe -d "$DISTRO" -- "$SCRIPTS/run_mpc.sh" "${MPC_ARGS[@]}" \
    "${REMORA_TAB[@]}" "${FOCUS[@]}"

if [ $FLY = 1 ]; then
    # Detached, so it keeps going after this launcher (or the terminal that ran it) exits.
    FLY_ARGS=(180); [ $REAL = 1 ] && FLY_ARGS=(--position --alt "$START_ALT" --ready-file "$READY_FILE" 180)
    [ $REAL = 1 ] && [ $WHALES = 1 ] && FLY_ARGS=(--wait-file "$SPAWNED_FILE" "${FLY_ARGS[@]}")
    [ $REAL = 1 ] && [ "$WORLD" = sea ] && FLY_ARGS=(--wait-file "$RIPPLES_FILE" "${FLY_ARGS[@]}")
    setsid nohup "$SCRIPTS/auto_fly.sh" "${FLY_ARGS[@]}" >"$HOME/px4_ws/auto_fly.log" 2>&1 < /dev/null &
    echo "auto-fly started: takes off once everything is ready (log: ~/px4_ws/auto_fly.log)"
fi
