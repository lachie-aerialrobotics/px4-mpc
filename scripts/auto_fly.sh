#!/usr/bin/env bash
# Arm PX4 SITL and hand it to the MPC (Offboard mode) as soon as everything is ready.
# The MPC then takes off by itself to its current setpoint (default ENU (0, 0, 3)).
# Used by launch_mpc_demo.sh --fly and test_mpc_headless.sh; can also be run by hand
# once the sim, XRCE agent and MPC node are up.
#
# Usage: auto_fly.sh [timeout_s]   (default 120). Exit 0 once armed + Offboard, else 1.

TIMEOUT="${1:-120}"
PX4_BIN="$HOME/px4_ws/PX4-Autopilot-AAM/build/px4_sitl_default/bin"

log() { echo "[auto_fly] $*"; }
field() {  # field <topic> <name>: latest value of one uORB field, via the PX4 client
    "$PX4_BIN/px4-listener" "$1" 2>/dev/null | awk -v f="$2:" '$1 == f { print $2; exit }'
}

deadline=$((SECONDS + TIMEOUT))

log "waiting for PX4..."
until [ -S /tmp/px4-sock-0 ] && pgrep -x px4 >/dev/null; do
    [ $SECONDS -ge $deadline ] && { log "timed out waiting for PX4"; exit 1; }
    sleep 1
done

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
