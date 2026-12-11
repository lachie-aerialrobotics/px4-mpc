#!/usr/bin/env bash
# Launch PX4 SITL with a Gazebo (gz) model (default x500); with --qgc also QGroundControl on Windows.
# Lives in px4-mpc/scripts/ (backed up in git); ~/px4_ws/launch_sim.sh is a symlink to it.
# Usage: ~/px4_ws/launch_sim.sh [--headless] [--speed N] [--model M] [--world W] [model]
#   model: x500 (default) or tricopter_base (gz_ prefix optional); see sim_models.sh
#   --headless  run Gazebo without its GUI window (e.g. when RViz shows the vehicle);
#               less load on the GPU and on WSLg's display connection.
#   --speed N   run the simulation N times faster than real time (PX4_SIM_SPEED_FACTOR).
#               Fine for the MPC up to ~4 (everything runs on sim time); see CLAUDE.md.
#   --world W   Gazebo world (PX4_GZ_WORLD): default, or sea (water surface for the whale sim)
#   --no-video  don't stream the Gazebo camera to QGC on Windows (UDP 5600)
#   --qgc       also open QGroundControl on Windows (not by default: the Herelink is the GCS;
#               PX4's link to the Windows host stays up, so QGC opened by hand still connects)
# From Windows/Claude: wt.exe -w new --title "PX4 SITL x500" wsl.exe -d Ubuntu-22.04 -- /home/lachie/px4_ws/launch_sim.sh
# Stop with `shutdown` at the pxh> prompt (or Ctrl+C): Gazebo and this window close too.
# Note: don't edit this file while a sim launched from it is running (bash reads scripts as it goes).

while [ $# -gt 0 ]; do
    case "$1" in
        --headless) export HEADLESS=1; shift ;;   # read by PX4's px4-rc.gzsim: skips `gz sim -g`
        --speed) [ "$2" != 1 ] && export PX4_SIM_SPEED_FACTOR="$2"; shift 2 ;;
        --model) MODEL_ARG="$2"; shift 2 ;;
        --world) export PX4_GZ_WORLD="$2"; shift 2 ;;
        --no-video) NO_VIDEO=1; shift ;;
        --qgc) OPEN_QGC=1; shift ;;
        *) break ;;
    esac
done

SCRIPTS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
source "$SCRIPTS/sim_models.sh"
MODEL="$(sim_model_name "${MODEL_ARG:-${1:-x500}}")"

source /opt/ros/humble/setup.bash

PX4_DIR="${PX4_DIR:-$HOME/px4_ws/PX4-remora-wt}"   # REMORA firmware tree (branch remora_sim); override with PX4_DIR=...
PX4_BUILD="$PX4_DIR/build/px4_sitl_default"
QGC_EXE='C:\Program Files\QGroundControl\QGroundControl.exe'

# Sim time: PX4 reads ROS message timestamps as its own (Gazebo) clock instead of syncing them to
# the agent's wall clock. Matches the ROS side running with use_sim_time (gz_clock_bridge -> /clock).
export PX4_PARAM_UXRCE_DDS_SYNCT=0
# Joystick (QGC MANUAL_CONTROL) loss must not kick the vehicle out of Offboard: the MPC holds
# position itself when sticks stop arriving. COM_RCL_EXCEPT bit 2 = Offboard (default 0 would
# trigger NAV_RCL_ACT, Return, e.g. after turning QGC's virtual joystick off).
export PX4_PARAM_COM_RCL_EXCEPT=4
# Per-model parameter overrides (e.g. the real hover thrust): sim_models.sh
sim_model_env "$MODEL"
# --no-video: keep PX4's Gazebo camera stream (UDP 5600) off the Windows host, e.g. when
# remora's camera_node sends its overlay stream to QGC there instead.
[ "${NO_VIDEO:-0}" = 1 ] && export PX4_VIDEO_HOST_IP=127.0.0.1

# Render Gazebo on the NVIDIA GPU instead of the integrated one (WSLg / d3d12).
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA

# A PX4 that was killed leaves its socket and lock behind, and the next PX4 then refuses to start.
if ! pgrep -x px4 >/dev/null; then
    rm -f /tmp/px4-sock-* /tmp/px4_lock-*
fi

# With --qgc, open QGroundControl on Windows unless it's already running.
# Backgrounded: `cmd.exe /c start` does not return until QGC closes.
if [ "${OPEN_QGC:-0}" = 1 ] && ! tasklist.exe /FI "IMAGENAME eq QGroundControl.exe" 2>/dev/null | grep -qi qgroundcontrol; then
    (cd /mnt/c && cmd.exe /c start "" "$QGC_EXE" </dev/null >/dev/null 2>&1 &)
fi

stop_gazebo() {
    pkill -f "^gz sim .*$PX4_DIR" 2>/dev/null
    pkill -f "^gz sim -g" 2>/dev/null
}

# Helper running alongside PX4:
# 1. WSL2 uses NAT networking, so PX4's default GCS link (localhost:14550) never reaches
#    Windows. Once PX4 is up, add a MAVLink link aimed at the Windows host instead.
#    (px4-mavlink returns 255 even when this works; check with `px4-listener telemetry_status`.)
# 2. PX4's `shutdown` leaves Gazebo running, and `make` waits on Gazebo, so this window
#    would never close. When PX4 exits, stop Gazebo.
WIN_HOST=$(ip route show default | awk '{print $3}')
STARTED_FLAG=$(mktemp -u /tmp/px4_sim_started.XXXXXX)
(
    for _ in $(seq 1 180); do
        if [ -S /tmp/px4-sock-0 ] && pgrep -x px4 >/dev/null; then
            touch "$STARTED_FLAG"
            sleep 3
            (cd "$PX4_BUILD" && ./bin/px4-mavlink start -x -u 14559 -r 4000000 -f -t "$WIN_HOST" -o 14550 >/dev/null 2>&1)
            # Offboard link (MAVROS, udp 14540), applied once PX4 has finished booting (set
            # earlier, it does not stick):
            #  - data rate capped like the real drone's 921600-baud serial link to the companion
            #    computer (~92 KB/s) instead of SITL's 4 MB/s, which made MAVROS cost ~1.7 cores;
            #    PX4 scales its stream rates down to fit (the MPC uses XRCE, not this link);
            #  - every rangefinder sample (10 Hz sensor) passed, not PX4's default 10 Hz
            #    DISTANCE_SENSOR cap, which aliases it down to ~7 Hz.
            (sleep 10 && cd "$PX4_BUILD" \
                && ./bin/px4-mavlink stop -u 14580 >/dev/null 2>&1 && sleep 1 \
                && ./bin/px4-mavlink start -x -u 14580 -r 92160 -f -m onboard -o 14540 >/dev/null 2>&1 \
                && sleep 1 && ./bin/px4-mavlink stream -u 14580 -s DISTANCE_SENSOR -r 50 >/dev/null 2>&1) &
            while pgrep -x px4 >/dev/null; do sleep 2; done
            stop_gazebo
            exit 0
        fi
        sleep 1
    done
) &

cd "$PX4_DIR" || exit 1
make px4_sitl "$MODEL"
status=$?
stop_gazebo

# Windows Terminal keeps the window open when the command fails. `make` reports a failure
# even after a normal `shutdown`, so exit cleanly if PX4 actually ran: the window closes.
# If PX4 never started, keep the failure so the error stays readable.
if [ -e "$STARTED_FLAG" ]; then
    rm -f "$STARTED_FLAG"
    exit 0
fi
exit $status
