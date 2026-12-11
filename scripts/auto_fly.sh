#!/usr/bin/env bash
# Arm PX4 SITL and hand it to the MPC (Offboard mode) as soon as everything is ready.
# The MPC then takes off by itself to its current setpoint (default ENU (0, 0, 3)).
# Used by launch_mpc_demo.sh --fly and test_mpc_headless.sh; can also be run by hand
# once the sim, XRCE agent and MPC node are up.
#
# Usage: auto_fly.sh [timeout_s]   (default 120). Exit 0 once armed + Offboard, else 1.
#        auto_fly.sh --position [timeout_s]: no MPC (the real remora drone's way of flying): take
#        off with PX4's Takeoff mode, then switch to Position mode for the pilot's sticks (QGC
#        virtual joystick or a USB joystick set up in QGC). Exit 0 once in Position mode.
#        With --alt H, the takeoff goes to H m (MIS_TAKEOFF_ALT, restored afterwards); with
#        --ready-file F, F is created once the drone hovers there (herelink_rc waits for it).

POSITION=0; ALT=; READY_FILE=
while [ $# -gt 0 ]; do
    case "$1" in
        --position) POSITION=1; shift ;;
        --alt) ALT="$2"; shift 2 ;;
        --ready-file) READY_FILE="$2"; shift 2 ;;
        *) break ;;
    esac
done
TIMEOUT="${1:-120}"
PX4_BIN="${PX4_DIR:-$HOME/px4_ws/PX4-remora-wt}/build/px4_sitl_default/bin"

log() { echo "[auto_fly] $*"; }
field() {  # field <topic> <name>: latest value of one uORB field, via the PX4 client
    "$PX4_BIN/px4-listener" "$1" 2>/dev/null | awk -v f="$2:" '$1 == f { print $2; exit }'
}

field_param() {  # current value of a PX4 parameter
    "$PX4_BIN/px4-param" show "$1" 2>/dev/null | awk -v p="$1" '$0 ~ p" \\[" {print $NF; exit}'
}

deadline=$((SECONDS + TIMEOUT))

log "waiting for PX4..."
until [ -S /tmp/px4-sock-0 ] && pgrep -x px4 >/dev/null; do
    [ $SECONDS -ge $deadline ] && { log "timed out waiting for PX4"; exit 1; }
    sleep 1
done

if [ $POSITION = 1 ]; then
    log "waiting for preflight checks (EKF, sensors)..."
    until [ "$(field vehicle_status pre_flight_checks_pass)" = "True" ]; do
        [ $SECONDS -ge $deadline ] && { log "timed out: preflight checks never passed"; exit 1; }
        sleep 1
    done
    OLD_ALT=
    if [ -n "$ALT" ]; then
        OLD_ALT="$(field_param MIS_TAKEOFF_ALT)"
        "$PX4_BIN/px4-param" set MIS_TAKEOFF_ALT "$ALT" >/dev/null 2>&1
    fi
    # nav_state 17 = AUTO_TAKEOFF, 4 = AUTO_LOITER (Hold, once at MIS_TAKEOFF_ALT), 2 = POSCTL
    until [ "$(field vehicle_status arming_state)" = "2" ]; do
        [ $SECONDS -ge $deadline ] && { log "timed out: could not arm + take off"; exit 1; }
        "$PX4_BIN/px4-commander" takeoff >/dev/null 2>&1
        sleep 2
    done
    log "taking off..."
    until [ "$(field vehicle_status nav_state)" = "4" ]; do
        [ $SECONDS -ge $deadline ] && { log "timed out: takeoff did not finish"; exit 1; }
        sleep 1
    done
    log "at takeoff altitude${ALT:+ ($ALT m)} (Hold); switching to Position mode..."
    [ -n "$OLD_ALT" ] && "$PX4_BIN/px4-param" set MIS_TAKEOFF_ALT "$OLD_ALT" >/dev/null 2>&1
    for _ in 1 2 3 4 5; do
        "$PX4_BIN/px4-commander" mode posctl >/dev/null 2>&1
        sleep 1
        if [ "$(field vehicle_status nav_state)" = "2" ]; then
            log "in Position mode: fly with the sticks (QGC joystick); the gimbal pitch is on Aux 1"
            [ -n "$READY_FILE" ] && touch "$READY_FILE"
            exit 0
        fi
    done
    log "Position mode refused (no stick input?): enable QGC's virtual joystick or a USB joystick," \
        "then pick Position in QGC. The drone holds position meanwhile."
    [ -n "$READY_FILE" ] && touch "$READY_FILE"
    exit 1
fi

# Offboard can only be entered while offboard_control_mode is streaming (the MPC sends it at 50 Hz).
log "waiting for the MPC's offboard_control_mode stream..."
until [ "$(field offboard_control_mode body_rate)" = "True" ]; do
    [ $SECONDS -ge $deadline ] && { log "timed out: is the MPC node and the XRCE agent running?"; exit 1; }
    sleep 1
done

log "waiting for preflight checks (EKF, sensors)..."
until [ "$(field vehicle_status pre_flight_checks_pass)" = "True" ]; do
    [ $SECONDS -ge $deadline ] && { log "timed out: preflight checks never passed"; exit 1; }
    sleep 1
done

while [ $SECONDS -lt $deadline ]; do
    "$PX4_BIN/px4-commander" mode offboard >/dev/null 2>&1
    sleep 0.5
    "$PX4_BIN/px4-commander" arm >/dev/null 2>&1
    sleep 1
    # arming_state 2 = ARMED, nav_state 14 = OFFBOARD
    if [ "$(field vehicle_status arming_state)" = "2" ] && [ "$(field vehicle_status nav_state)" = "14" ]; then
        log "armed and in Offboard: the MPC is flying"
        exit 0
    fi
done
log "timed out: could not arm + enter Offboard (check the PX4 console for the reason)"
exit 1
