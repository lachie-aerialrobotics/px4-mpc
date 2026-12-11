#!/usr/bin/env bash
# Fully headless MPC test: PX4 SITL + Gazebo server (no GUI), XRCE agent, MPC node (no RViz),
# no QGroundControl and no windows. Auto-arms into Offboard, flies a setpoint sequence,
# prints tracking metrics, and always tears everything down.
#
# Usage: test_mpc_headless.sh [--speed N] [--hold S] [--tol M] [--no-build] [--model M] [--circle]
#                              [--mpc-arg K:=V]... [--test-arg ARG]...
#   --speed N   simulation speed factor (PX4_SIM_SPEED_FACTOR), default 4. Everything runs on
#               Gazebo's sim time, but nothing makes Gazebo wait for the MPC: if one MPC update
#               takes longer than 20/N ms of wall time, it falls behind and controls less often.
#               The result prints the MPC's command rate in sim time to catch that (should be 50 Hz).
#               Measured 2026-12-10: x4 keeps 50 Hz (MPC thread ~85% of a core); x8 saturates it
#               (47.6 Hz) and Gazebo only reaches ~x6. Use --speed 1 for a real-time run.
#   --hold S    seconds per setpoint (default 10; e.g. 6 for a quicker run)
#   --tol M     pass tolerance in metres (default 0.3)
#   --no-build  skip `make px4_sitl` (by default it runs and is a no-op if nothing changed)
#   --model M   x500 (default) or tricopter_base; see sim_models.sh
#   --world W   Gazebo world (PX4_GZ_WORLD): default (default) or sea
#   --circle    fly the circle trajectory test instead of the setpoint steps
#   --joystick  MPC in joystick mode; stick steps sent as MAVLink MANUAL_CONTROL (see
#               mpc_tracking_test.py); e.g. --test-arg --set --test-arg max_rate=1.0
#   --test-arg ARG  extra argument for mpc_tracking_test.py (repeatable), e.g.
#               --circle --test-arg --radius --test-arg 3 --test-arg --yaw-mode --test-arg tangent
#   --mpc-arg K:=V  extra launch argument for mpc_quadrotor_launch.py (repeatable), e.g.
#               --mpc-arg thrust_scale:=0.8 --mpc-arg disturbance_time_constant:=0
#               (a model-mismatch run with the disturbance estimator off)
# Exit code: 0 pass, 1 tracking fail, 2 setup/startup error.
# Logs and the trajectory CSV go to ~/px4_ws/test_logs/<timestamp>/.

SPEED=4; HOLD=10; TOL=0.3; BUILD=1; MPC_ARGS=(); MODEL_ARG=x500; TEST_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --speed) SPEED="$2"; shift 2 ;;
        --hold) HOLD="$2"; shift 2 ;;
        --tol) TOL="$2"; shift 2 ;;
        --no-build) BUILD=0; shift ;;
        --mpc-arg) MPC_ARGS+=("$2"); shift 2 ;;
        --model) MODEL_ARG="$2"; shift 2 ;;
        --world) WORLD="$2"; shift 2 ;;
        --circle) TEST_ARGS+=(--trajectory circle); shift ;;
        --joystick) TEST_ARGS+=(--trajectory joystick); MPC_ARGS+=(trajectory:=joystick); shift ;;
        --test-arg) TEST_ARGS+=("$2"); shift 2 ;;
        *) echo "unknown option: $1"; exit 2 ;;
    esac
done

SCRIPTS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
source "$SCRIPTS/sim_models.sh"
MODEL="$(sim_model_name "$MODEL_ARG")"
MPC_ARGS=($(sim_model_mpc_args "$MODEL") "${MPC_ARGS[@]}")
PX4_DIR="${PX4_DIR:-$HOME/px4_ws/PX4-remora-wt}"
PX4_BUILD="$PX4_DIR/build/px4_sitl_default"
LOG_DIR="$HOME/px4_ws/test_logs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$LOG_DIR"
log() { echo "[test $(date +%H:%M:%S)] $*"; }

if pgrep -x px4 >/dev/null || pgrep -f "[g]z sim" >/dev/null || pgrep -f "[M]icroXRCEAgent" >/dev/null; then
    log "a sim, Gazebo or XRCE agent is already running: stop it first (stop_mpc_demo.sh)"
    exit 2
fi

source /opt/ros/humble/setup.bash
source "$HOME/px4_ws/install/setup.bash"
export ACADOS_SOURCE_DIR="$HOME/acados"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$HOME/acados/lib"
export GZ_IP=127.0.0.1   # same gz-transport interface as PX4's Gazebo, for gz_clock_bridge

PIDS=()
cleanup() {
    log "cleaning up"
    # Restore the airframe default (PX4 SITL saves params across runs; see NAV_DLL_ACT below).
    [ -S /tmp/px4-sock-0 ] && "$PX4_BUILD/bin/px4-param" reset NAV_DLL_ACT >/dev/null 2>&1
    for pid in "${PIDS[@]}"; do kill -TERM "$pid" 2>/dev/null; done
    "$PX4_BUILD/bin/px4-shutdown" >/dev/null 2>&1
    for _ in 1 2 3 4 5; do
        alive=0; for pid in "${PIDS[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1; done
        [ $alive = 0 ] && break; sleep 1
    done
    for pid in "${PIDS[@]}"; do kill -9 "$pid" 2>/dev/null; done
    pkill -f "[m]pc_quadrotor|[p]x4_mpc/mpc_ground_target|[p]x4_mpc/whale_sim|[g]z_clock_bridge" 2>/dev/null
    pkill -x px4 2>/dev/null
    pkill -f "^gz sim .*$PX4_DIR" 2>/dev/null
    # Wait for slow exits (Gazebo server, MPC node) so a back-to-back run starts clean.
    for _ in $(seq 1 10); do
        pgrep -f "[m]pc_quadrotor|[p]x4_mpc/mpc_ground_target|[p]x4_mpc/whale_sim|[g]z_clock_bridge|[g]z sim .*$PX4_DIR|[M]icroXRCEAgent" >/dev/null || break
        sleep 1
    done
    pkill -9 -f "[m]pc_quadrotor|[p]x4_mpc/mpc_ground_target|[p]x4_mpc/whale_sim|[g]z_clock_bridge|[g]z sim .*$PX4_DIR|[M]icroXRCEAgent" 2>/dev/null
    rm -f /tmp/px4-sock-* /tmp/px4_lock-*
}
trap cleanup EXIT

T0=$SECONDS
if [ $BUILD = 1 ]; then
    log "building PX4 SITL (no-op if unchanged)"
    (cd "$PX4_DIR" && make px4_sitl >"$LOG_DIR/build.log" 2>&1) || { log "PX4 build failed: $LOG_DIR/build.log"; exit 2; }
fi
rm -f /tmp/px4-sock-* /tmp/px4_lock-*

log "starting XRCE agent, PX4 + headless Gazebo (speed x$SPEED, $MODEL), MPC node (sim time)"
"$HOME/.local/bin/MicroXRCEAgent" udp4 -p 8888 >"$LOG_DIR/agent.log" 2>&1 &
PIDS+=($!); disown

# Run the px4 binary directly in daemon mode (-d: no pxh shell), as `make px4_sitl $MODEL` would.
(
    cd "$PX4_BUILD/rootfs" || exit 1
    export PX4_SIM_MODEL="$MODEL" GZ_IP=127.0.0.1 HEADLESS=1
    [ -n "${WORLD:-}" ] && export PX4_GZ_WORLD="$WORLD"
    export PX4_PARAM_UXRCE_DDS_SYNCT=0   # sim time: see launch_sim.sh
    sim_model_env "$MODEL"   # per-model parameter overrides (hover thrust...)
    [ "$SPEED" != 1 ] && export PX4_SIM_SPEED_FACTOR="$SPEED"
    exec ../bin/px4 -d
) >"$LOG_DIR/px4.log" 2>&1 &
PIDS+=($!); disown

mkdir -p "$HOME/px4_ws/mpc_run"
(cd "$HOME/px4_ws/mpc_run" && exec ros2 launch px4_mpc mpc_quadrotor_launch.py rviz:=false "${MPC_ARGS[@]}") >"$LOG_DIR/mpc.log" 2>&1 &
PIDS+=($!); disown

# The x500 airframe sets NAV_DLL_ACT=2 (RTL on data-link loss), which also makes PX4 refuse to
# arm without a ground station. There is no QGC here, so disable it for this run (reset on exit).
for _ in $(seq 1 60); do [ -S /tmp/px4-sock-0 ] && break; sleep 1; done
sleep 2
"$PX4_BUILD/bin/px4-param" set NAV_DLL_ACT 0 >/dev/null 2>&1

# Start the test driver first: it waits for arming, so it also measures the takeoff.
python3 "$SCRIPTS/mpc_tracking_test.py" --hold "$HOLD" --tol "$TOL" --speed "$SPEED" "${TEST_ARGS[@]}" \
    --csv "$LOG_DIR/trajectory.csv" >"$LOG_DIR/result.txt" 2>&1 &
TEST_PID=$!

if ! "$SCRIPTS/auto_fly.sh" 180 >"$LOG_DIR/auto_fly.log" 2>&1; then
    kill "$TEST_PID" 2>/dev/null
    log "could not get airborne: $(tail -1 "$LOG_DIR/auto_fly.log")"
    log "logs: $LOG_DIR"
    grep -h -i -E "error|preflight fail|exception" "$LOG_DIR/px4.log" "$LOG_DIR/mpc.log" 2>/dev/null | tail -8
    exit 2
fi
log "armed + Offboard after $((SECONDS - T0)) s; flying setpoint sequence"

wait "$TEST_PID"
status=$?
cat "$LOG_DIR/result.txt"

if pgrep -f "[m]pc_quadrotor" >/dev/null; then :; else
    log "WARNING: the MPC node exited during the test; see $LOG_DIR/mpc.log"
fi
log "total wall time $((SECONDS - T0)) s; logs: $LOG_DIR"
exit $status
