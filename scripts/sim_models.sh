# Per-model simulation settings, sourced by launch_sim.sh and test_mpc_headless.sh.
#
#   sim_model_name NAME   -> prints the PX4 make target / PX4_SIM_MODEL (gz_ prefix added)
#   sim_model_env  MODEL  -> exports PX4_PARAM_* overrides for that model (applied by PX4's rcS
#                            with `param set`, so they beat the airframe's `param set-default`)
#
# Models: x500 (default), tricopter_base (coaxial Y6 tricopter, PX4-Autopilot-AAM airframe 22001).

sim_model_name() {
    local m="${1:-x500}"
    case "$m" in gz_*) echo "$m" ;; *) echo "gz_$m" ;; esac
}

# MPC launch arguments for a model (prepended, so the caller's own arguments win).
sim_model_mpc_args() {
    case "$1" in
        # Linear rotor drag [1/s] = rotors * rotorDragCoefficient * hover rotor speed / mass, from
        # the Gazebo models (used by mpc_ground_target's model).
        gz_x500) echo "drag_coefficient:=0.12" ;;
        gz_tricopter_base) echo "drag_coefficient:=0.016" ;;
    esac
}

sim_model_env() {
    case "$1" in
        gz_x500)
            # The airframe sets MPC_THR_HOVER 0.60, but it really hovers at ~0.72 (PX4's hover
            # thrust estimate). The MPC uses MPC_THR_HOVER until that estimate is valid (and PX4's
            # own estimator starts from it), so a wrong value shows up as a takeoff overshoot.
            export PX4_PARAM_MPC_THR_HOVER=0.72
            ;;
        gz_tricopter_base)
            # Airframe 22001 leaves MPC_THR_HOVER at PX4's default 0.5. With the MN605-S KV320 +
            # P22x6.6 motor model (6S data) the predicted hover command is 0.356 and PX4's hover
            # thrust estimate in SITL is ~0.354 (measured 2026-12-10).
            export PX4_PARAM_MPC_THR_HOVER=0.36
            ;;
    esac
}
