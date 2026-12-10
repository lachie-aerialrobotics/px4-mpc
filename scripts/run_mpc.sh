#!/usr/bin/env bash
# Run the px4-mpc quadrotor MPC + RViz (ros2 launch px4_mpc mpc_quadrotor_launch.py).
# Used by launch_mpc_demo.sh; can also be run on its own while the sim and XRCE agent are up.
# Note: don't edit this file while a demo started from it is running (bash reads scripts as it goes).

source /opt/ros/humble/setup.bash
source "$HOME/px4_ws/install/setup.bash"

export ACADOS_SOURCE_DIR="$HOME/acados"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$HOME/acados/lib"
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA   # RViz on the NVIDIA GPU
export GZ_IP=127.0.0.1   # same gz-transport interface as PX4's Gazebo, for gz_clock_bridge

# The MPC generates and compiles its acados solver into the current folder at startup.
mkdir -p "$HOME/px4_ws/mpc_run"
cd "$HOME/px4_ws/mpc_run" || exit 1

ros2 launch px4_mpc mpc_quadrotor_launch.py "$@"   # e.g. trajectory:=joystick
# Exit cleanly so Windows Terminal closes the tab after a stop (Ctrl+C / stop_mpc_demo.sh).
exit 0
