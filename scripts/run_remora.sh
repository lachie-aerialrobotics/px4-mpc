#!/usr/bin/env bash
# Run remora (REMORA-AAD/remora, ~/remora_ws) against the simulation: MAVROS on PX4 SITL,
# gimbal_node + camera_node_sim on the simulated SIYI, drone pose, projectile and HUD nodes
# (remora_targeting remora_sim_launch.py). Used by launch_mpc_demo.sh --real.
# Needs the SIYI address on the loopback: sudo ip addr add 192.168.144.25/32 dev lo

source /opt/ros/humble/setup.bash
source "$HOME/px4_ws/install/setup.bash"
source "$HOME/remora_ws/install/setup.bash"

if [ "${1:-}" = --herelink ]; then
    # Overlay to herelink_rc's relay (127.0.0.2:5600), which sends it to the Herelink and QGC.
    # Not 127.0.0.1: launch_sim.sh --no-video parks PX4's plain camera stream on 127.0.0.1:5600.
    export REMORA_VIDEO_HOST=127.0.0.2; shift
fi
# camera_node opens the SIYI's RTSP stream once at startup and doesn't retry: wait for siyi_sim's
# server (192.168.144.25:8554), plus a few seconds for its first frames.
for _ in $(seq 1 120); do
    timeout 1 bash -c 'exec 3<>/dev/tcp/192.168.144.25/8554' 2>/dev/null && break
    sleep 1
done
sleep 5
# ...and if it still missed the stream (no connection 20 s after starting), start remora again.
connected() { ss -tnp state established 2>/dev/null | grep 'camera_node' | grep -q ':8554 '; }
for try in 1 2 3 4 5; do
    ros2 launch remora_targeting remora_sim_launch.py "$@" &
    pid=$!
    for _ in $(seq 1 20); do connected && break; sleep 1; done
    if connected || ! kill -0 $pid 2>/dev/null; then
        wait $pid
        break
    fi
    echo "run_remora: camera_node didn't connect to the SIYI video (try $try): restarting remora"
    kill -INT $pid; wait $pid
    sleep 3
done
exit 0
