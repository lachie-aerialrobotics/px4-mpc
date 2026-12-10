#!/usr/bin/env python3
"""Fly the quadrotor MPC through a sequence of ENU setpoints and report tracking metrics.

Expects PX4 SITL (armed, Offboard), the XRCE agent and the mpc_quadrotor node to be running
(test_mpc_headless.sh sets all of that up). Times are the messages' PX4 timestamps, which with
UXRCE_DDS_SYNCT=0 are PX4's own clock, i.e. Gazebo sim time (at any --speed).

Exit code: 0 if every step ends within --tol metres of its setpoint, 1 otherwise, 2 on setup errors.
"""
import argparse
import csv
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from px4_msgs.msg import VehicleLocalPosition, VehicleStatus, VehicleRatesSetpoint
from mpc_msgs.srv import SetPose

# (label, x east, y north, z up). The first entry is the MPC's own default setpoint: it is
# not sent, only waited for, and measures the takeoff from the ground.
DEFAULT_STEPS = [
    ("takeoff", 0.0, 0.0, 3.0),
    ("east 5", 5.0, 0.0, 3.0),
    ("north 5 + up 2", 5.0, 5.0, 5.0),
    ("west 5 + down 2", 0.0, 5.0, 3.0),
    ("home", 0.0, 0.0, 3.0),
]


class Tracker(Node):
    def __init__(self):
        super().__init__("mpc_tracking_test")
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self.on_pos, qos)
        # vehicle_status is a versioned topic in PX4 >= 1.16, hence the _v1 suffix.
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v1", self.on_status, qos)
        # The MPC's rate commands, to check it keeps its 50 Hz in sim time at --speed > 1
        # (nothing makes Gazebo wait for it). Counted, not timed: sim time comes from PX4 above.
        self.create_subscription(VehicleRatesSetpoint, "/fmu/in/vehicle_rates_setpoint", self.on_cmd,
                                 QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                            history=HistoryPolicy.KEEP_LAST, depth=100))
        self.cmd_count = 0
        self.client = self.create_client(SetPose, "/set_pose")
        self.samples = []  # (t [s], x, y, z) in ENU; t = message timestamp (ROS time)
        self.armed = False

    def on_cmd(self, msg):
        self.cmd_count += 1

    def on_status(self, msg):
        self.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def on_pos(self, msg):
        # NED -> ENU, matching the MPC and RViz.
        self.samples.append((msg.timestamp * 1e-6, float(msg.y), float(msg.x), float(-msg.z)))

    def now(self):
        return self.samples[-1][0] if self.samples else None

    def spin_until_sim(self, t_end, wall_timeout):
        wall_end = time.monotonic() + wall_timeout
        while (self.now() is None or self.now() < t_end) and time.monotonic() < wall_end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.now() is not None and self.now() >= t_end

    def set_pose(self, x, y, z):
        req = SetPose.Request()
        req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, z
        req.pose.orientation.w = 1.0
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        return future.done()


def step_metrics(samples, start, target, tol):
    """Final error, settling time, overshoot and RMS error after settling for one step."""
    def err(s):
        return math.dist(s[1:], target)

    t0, t_end = samples[0][0], samples[-1][0]
    final = [s for s in samples if s[0] >= t_end - 1.0]          # last 1 s
    final_err = sum(err(s) for s in final) / len(final)

    settle = None  # first time after which the error stays within tol
    for i in range(len(samples) - 1, -1, -1):
        if err(samples[i]) > tol:
            settle = samples[i + 1][0] - t0 if i + 1 < len(samples) else None
            break
    else:
        settle = 0.0

    # Overshoot: how far past the target the vehicle went, along the step direction.
    d = [t - s for t, s in zip(target, start)]
    dist = math.sqrt(sum(c * c for c in d))
    overshoot = 0.0
    if dist > 1e-6:
        u = [c / dist for c in d]
        overshoot = max(0.0, max(sum((p - t) * c for p, t, c in zip(s[1:], target, u)) for s in samples))

    settled = [s for s in samples if settle is not None and s[0] - t0 >= settle]
    rms = math.sqrt(sum(err(s) ** 2 for s in settled) / len(settled)) if settled else float("nan")
    return final_err, settle, overshoot, rms


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hold", type=float, default=10.0, help="seconds per setpoint (default 10)")
    ap.add_argument("--tol", type=float, default=0.3, help="pass/settle tolerance in metres (default 0.3)")
    ap.add_argument("--speed", type=float, default=1.0, help="sim speed factor, only to size wall-clock timeouts")
    ap.add_argument("--csv", help="write the full trajectory to this CSV file")
    ap.add_argument("--arm-timeout", type=float, default=240.0, help="wall seconds to wait for arming")
    args = ap.parse_args()

    rclpy.init()
    node = Tracker()
    wall = lambda sim_s: 3.0 * sim_s / args.speed + 15.0  # generous wall-clock timeout

    if not node.client.wait_for_service(timeout_sec=30.0):
        print("ERROR: /set_pose service not available (is the MPC node running?)")
        return 2
    if not node.spin_until_sim(0.0, 60.0):
        print("ERROR: no /fmu/out/vehicle_local_position (is the XRCE agent running?)")
        return 2

    # Start measuring at arming, so the first step captures the MPC's takeoff from the ground.
    wall_end = time.monotonic() + args.arm_timeout
    while not node.armed and time.monotonic() < wall_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not node.armed:
        print("ERROR: vehicle never armed")
        return 2
    node.samples = node.samples[-1:]
    node.cmd_count = 0

    results, prev = [], node.samples[-1][1:]
    for i, (label, x, y, z) in enumerate(DEFAULT_STEPS):
        if i > 0 and not node.set_pose(x, y, z):
            print(f"ERROR: /set_pose call failed for step '{label}'")
            return 2
        first = len(node.samples)
        t_start = node.now()
        if not node.spin_until_sim(t_start + args.hold, wall(args.hold)):
            print(f"ERROR: sim time stopped advancing during step '{label}'")
            return 2
        seg = node.samples[first:]
        results.append((label, (x, y, z), *step_metrics(seg, prev, (x, y, z), args.tol)))
        prev = (x, y, z)

    if args.csv:
        with open(args.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t_s", "x_east", "y_north", "z_up"])
            w.writerows(node.samples)

    ok = all(r[2] <= args.tol for r in results)
    flown = node.samples[-1][0] - node.samples[0][0]
    mpc_rate = node.cmd_count / flown if flown > 0 else 0.0
    print(f"\nMPC tracking test ({args.hold:g} s per step, tolerance {args.tol:g} m)")
    print(f"{'step':<18}{'target (E,N,U)':<20}{'final err':>10}{'settle':>9}{'overshoot':>11}{'rms':>8}")
    for label, tgt, final_err, settle, overshoot, rms in results:
        settle_s = f"{settle:.1f}s" if settle is not None else "never"
        print(f"{label:<18}{str(tgt):<20}{final_err:>9.3f}m{settle_s:>9}{overshoot:>10.2f}m{rms:>7.3f}m"
              f"{'' if final_err <= args.tol else '  FAIL'}")
    note = "" if mpc_rate >= 45 else "  (below its 50 Hz: the MPC is not keeping up with the sim speed)"
    print(f"MPC command rate: {mpc_rate:.1f} Hz in sim time{note}")
    print(f"RESULT: {'PASS' if ok else 'FAIL'}")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
