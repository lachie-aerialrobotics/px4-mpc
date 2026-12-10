#!/usr/bin/env python3
"""Fly the quadrotor MPC through a sequence of ENU setpoints and report tracking metrics.

Expects PX4 SITL (armed, Offboard), the XRCE agent and the mpc_quadrotor node to be running
(test_mpc_headless.sh sets all of that up). Times are the messages' PX4 timestamps, which with
UXRCE_DDS_SYNCT=0 are PX4's own clock, i.e. Gazebo sim time (at any --speed).

Exit code: 0 if every step ends within --tol metres and --yaw-tol degrees of its setpoint,
1 otherwise, 2 on setup errors.

--trajectory circle: take off and hover, switch the MPC to a horizontal circle about the
takeoff point (via its parameters), fly --laps laps, switch back to hover. Reports the error
against the MPC's own reference point (/px4_mpc/reference, stamped in sim time), the radial and
altitude errors, the speed, and the yaw error; PASS if the RMS reference error after the speed
ramp is within --tol and the vehicle returns to hover within --tol.
"""
import argparse
import bisect
import csv
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition, VehicleStatus, VehicleRatesSetpoint
from mpc_msgs.srv import SetPose
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters
from visualization_msgs.msg import Marker

# (label, x east, y north, z up, yaw deg). Yaw is ENU: 0 = facing east, 90 = facing north.
# The first entry is the MPC's own default setpoint: it is not sent, only waited for, and
# measures the takeoff from the ground.
DEFAULT_STEPS = [
    ("takeoff", 0.0, 0.0, 3.0, 0.0),
    ("east 5", 5.0, 0.0, 3.0, 0.0),
    ("N5 U2, yaw 90", 5.0, 5.0, 5.0, 90.0),
    ("yaw 180 in place", 5.0, 5.0, 5.0, 180.0),
    ("W5 D2, keep 180", 0.0, 5.0, 3.0, 180.0),
    ("home, yaw -90", 0.0, 0.0, 3.0, -90.0),
]


def wrap_deg(a):
    """Wrap an angle in degrees to [-180, 180)."""
    return (a + 180.0) % 360.0 - 180.0


class Tracker(Node):
    def __init__(self):
        super().__init__("mpc_tracking_test")
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position", self.on_pos, qos)
        self.create_subscription(VehicleAttitude, "/fmu/out/vehicle_attitude", self.on_att, qos)
        # vehicle_status is a versioned topic in PX4 >= 1.16, hence the _v1 suffix.
        self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v1", self.on_status, qos)
        # The MPC's rate commands, to check it keeps its 50 Hz in sim time at --speed > 1
        # (nothing makes Gazebo wait for it). Counted, not timed: sim time comes from PX4 above.
        self.create_subscription(VehicleRatesSetpoint, "/fmu/in/vehicle_rates_setpoint", self.on_cmd,
                                 QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                            history=HistoryPolicy.KEEP_LAST, depth=100))
        self.cmd_count = 0
        self.cmds = []
        self.client = self.create_client(SetPose, "/set_pose")
        self.param_client = self.create_client(SetParameters, "/px4_mpc/mpc_quadrotor/set_parameters")
        # The MPC's current reference point and heading (sim-time stamped).
        self.create_subscription(Marker, "/px4_mpc/reference", self.on_ref, 50)
        self.refs = []     # (t [s], x, y, z, yaw deg)
        self.samples = []  # (t [s], x, y, z) in ENU; t = PX4 timestamp (sim time)
        self.yaws = []     # (t [s], yaw deg) in ENU
        self.armed = False

    def on_cmd(self, msg):
        self.cmd_count += 1
        # FRD body rates as sent to PX4 (timestamp = MPC node's sim time).
        self.cmds.append((msg.timestamp * 1e-6, msg.roll, msg.pitch, msg.yaw, msg.thrust_body[2]))

    def on_status(self, msg):
        self.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def on_ref(self, msg):
        o = msg.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (o.w * o.z + o.x * o.y), 1.0 - 2.0 * (o.y * o.y + o.z * o.z)))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.position
        self.refs.append((t, p.x, p.y, p.z, yaw))

    def set_params(self, **values):
        req = SetParameters.Request()
        for name, v in values.items():
            pv = ParameterValue()
            if isinstance(v, bool):
                pv.type, pv.bool_value = ParameterType.PARAMETER_BOOL, v
            elif isinstance(v, str):
                pv.type, pv.string_value = ParameterType.PARAMETER_STRING, v
            else:
                pv.type, pv.double_value = ParameterType.PARAMETER_DOUBLE, float(v)
            req.parameters.append(Parameter(name=name, value=pv))
        future = self.param_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done():
            return False
        bad = [r.reason for r in future.result().results if not r.successful]
        if bad:
            print(f"ERROR: parameters rejected: {bad}")
        return not bad

    def on_pos(self, msg):
        # NED -> ENU, matching the MPC and RViz.
        self.samples.append((msg.timestamp * 1e-6, float(msg.y), float(msg.x), float(-msg.z)))

    def on_att(self, msg):
        # PX4 attitude (NED/FRD) -> ENU/FLU, as the MPC and the visualizer do; then its yaw.
        q = msg.q
        w, x, y, z = q[0] + q[3], q[1] + q[2], q[1] - q[2], q[0] - q[3]
        n = math.sqrt(w * w + x * x + y * y + z * z)  # this conversion has norm sqrt(2): normalise,
        w, x, y, z = w / n, x / n, y / n, z / n        # or the yaw formula below is wrong away from 0/180
        yaw = math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
        self.yaws.append((msg.timestamp * 1e-6, yaw))

    def now(self):
        return self.samples[-1][0] if self.samples else None

    def spin_until_sim(self, t_end, wall_timeout):
        wall_end = time.monotonic() + wall_timeout
        while (self.now() is None or self.now() < t_end) and time.monotonic() < wall_end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.now() is not None and self.now() >= t_end

    def set_pose(self, x, y, z, yaw_deg):
        req = SetPose.Request()
        req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, z
        half = math.radians(yaw_deg) / 2.0
        req.pose.orientation.w, req.pose.orientation.z = math.cos(half), math.sin(half)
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


def yaw_metrics(yaws, target_deg, tol_deg):
    """Final |yaw error| (mean over the last 1 s, deg) and time until it stays within tol_deg."""
    if not yaws:
        return float("nan"), None
    def err(s):
        return abs(wrap_deg(s[1] - target_deg))
    t0, t_end = yaws[0][0], yaws[-1][0]
    final = [s for s in yaws if s[0] >= t_end - 1.0]
    final_err = sum(err(s) for s in final) / len(final)
    for i in range(len(yaws) - 1, -1, -1):
        if err(yaws[i]) > tol_deg:
            return final_err, (yaws[i + 1][0] - t0 if i + 1 < len(yaws) else None)
    return final_err, 0.0


def write_csv(node, args):
    if not args.csv:
        return
    files = [
        (args.csv, ["t_s", "x_east", "y_north", "z_up"], node.samples),
        (args.csv.replace(".csv", "_yaw.csv"), ["t_s", "yaw_deg_enu"], node.yaws),
        (args.csv.replace(".csv", "_cmd.csv"),
         ["t_s", "roll_rate_frd", "pitch_rate_frd", "yaw_rate_frd", "thrust_z_frd"], node.cmds),
        (args.csv.replace(".csv", "_ref.csv"), ["t_s", "x_east", "y_north", "z_up", "yaw_deg_enu"], node.refs),
    ]
    for path, header, rows in files:
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(rows)


def circle_test(node, args, wall):
    """Hover, fly --laps laps of a circle, return to hover. Returns the exit code."""
    hover_s = 8.0
    t0 = node.now()
    if not node.spin_until_sim(t0 + hover_s, wall(hover_s)):
        print("ERROR: sim time stopped advancing during takeoff")
        return 2
    takeoff_err = math.dist(node.samples[-1][1:], (0.0, 0.0, 3.0))

    if not node.set_params(trajectory="circle", circle_radius=args.radius, circle_speed=args.circle_speed,
                           yaw_mode=args.yaw_mode, circle_clockwise=args.clockwise):
        print("ERROR: could not switch the MPC to the circle trajectory")
        return 2
    t_circle = node.now()
    lap_s = 2.0 * math.pi * args.radius / args.circle_speed
    fly_s = args.ramp + args.laps * lap_s
    if not node.spin_until_sim(t_circle + fly_s, wall(fly_s)):
        print("ERROR: sim time stopped advancing during the circle")
        return 2
    t_end_circle = node.now()

    if not node.set_params(trajectory="hover"):
        return 2
    if not node.spin_until_sim(node.now() + 10.0, wall(10.0)):
        print("ERROR: sim time stopped advancing after the circle")
        return 2
    final = [s for s in node.samples if s[0] >= node.now() - 1.0]
    hover_err = sum(math.dist(s[1:], (0.0, 0.0, 3.0)) for s in final) / len(final)

    # Steady part: after the ramp plus 2 s. Pair each position sample with the latest reference
    # published at or before it (both sim time; the MPC publishes at 50 Hz).
    t_from = t_circle + args.ramp + 2.0
    refs = sorted(r for r in node.refs if t_circle <= r[0] <= t_end_circle)
    ref_times = [r[0] for r in refs]
    def ref_at(t):
        i = bisect.bisect_right(ref_times, t) - 1
        return refs[i] if i >= 0 and t - refs[i][0] <= 0.05 else None

    errs, radial, alt, speeds, yaw_errs = [], [], [], [], []
    seg = [s for s in node.samples if t_from <= s[0] <= t_end_circle]
    for k, s in enumerate(seg):
        r = ref_at(s[0])
        if r is None:
            continue
        errs.append(math.dist(s[1:], r[1:4]))
        radial.append(math.hypot(s[1], s[2]) - args.radius)
        alt.append(s[3] - 3.0)
        if k > 0 and s[0] > seg[k - 1][0]:
            speeds.append(math.hypot(s[1] - seg[k - 1][1], s[2] - seg[k - 1][2]) / (s[0] - seg[k - 1][0]))
    for t, yaw in node.yaws:
        if t_from <= t <= t_end_circle:
            r = ref_at(t)
            if r is not None:
                yaw_errs.append(abs(wrap_deg(yaw - r[4])))
    if not errs or not yaw_errs:
        print("ERROR: no reference samples matched (is /px4_mpc/reference published?)")
        return 2
    rms = lambda xs: math.sqrt(sum(x * x for x in xs) / len(xs))
    flown = node.samples[-1][0] - node.samples[0][0]
    mpc_rate = node.cmd_count / flown if flown > 0 else 0.0
    ok = rms(errs) <= args.tol and hover_err <= args.tol and rms(yaw_errs) <= args.yaw_tol

    print(f"\nMPC circle test: radius {args.radius:g} m, {args.circle_speed:g} m/s "
          f"({'clockwise' if args.clockwise else 'counter-clockwise'}), yaw {args.yaw_mode}, "
          f"{args.laps:g} laps (metrics from {args.ramp + 2:g} s); centripetal {args.circle_speed**2/args.radius:.2f} m/s^2")
    print(f"takeoff error after {hover_s:g} s:    {takeoff_err:.3f} m")
    print(f"reference error (RMS / max):    {rms(errs):.3f} / {max(errs):.3f} m"
          f"{'  FAIL' if rms(errs) > args.tol else ''}")
    print(f"radial error (mean / RMS):      {sum(radial)/len(radial):+.3f} / {rms(radial):.3f} m")
    print(f"altitude error (mean / RMS):    {sum(alt)/len(alt):+.3f} / {rms(alt):.3f} m")
    print(f"speed (mean, commanded):        {sum(speeds)/len(speeds):.3f} m/s ({args.circle_speed:g})")
    print(f"yaw error vs reference (RMS):   {rms(yaw_errs):.1f} deg"
          f"{'  FAIL' if rms(yaw_errs) > args.yaw_tol else ''}")
    print(f"back to hover, error after 10 s: {hover_err:.3f} m{'  FAIL' if hover_err > args.tol else ''}")
    note = "" if mpc_rate >= 45 else "  (below its 50 Hz: the MPC is not keeping up with the sim speed)"
    print(f"MPC command rate: {mpc_rate:.1f} Hz in sim time{note}")
    print(f"RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hold", type=float, default=10.0, help="seconds per setpoint (default 10)")
    ap.add_argument("--tol", type=float, default=0.3, help="pass/settle tolerance in metres (default 0.3)")
    ap.add_argument("--yaw-tol", type=float, default=5.0, help="yaw pass/settle tolerance in degrees (default 5)")
    ap.add_argument("--speed", type=float, default=1.0, help="sim speed factor, only to size wall-clock timeouts")
    ap.add_argument("--csv", help="write the full trajectory to this CSV file")
    ap.add_argument("--arm-timeout", type=float, default=240.0, help="wall seconds to wait for arming")
    ap.add_argument("--trajectory", choices=["steps", "circle"], default="steps")
    ap.add_argument("--radius", type=float, default=2.0, help="circle radius [m] (default 2)")
    ap.add_argument("--circle-speed", type=float, default=1.0, help="circle speed [m/s] (default 1)")
    ap.add_argument("--laps", type=float, default=2.0, help="laps after the speed ramp (default 2)")
    ap.add_argument("--ramp", type=float, default=3.0,
                    help="seconds excluded from the metrics after the circle starts (default 3)")
    ap.add_argument("--yaw-mode", choices=["fixed", "tangent"], default="fixed")
    ap.add_argument("--clockwise", action="store_true")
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
    node.yaws = node.yaws[-1:]
    node.cmd_count = 0

    if args.trajectory == "circle":
        code = circle_test(node, args, wall)
        write_csv(node, args)
        node.destroy_node()
        rclpy.shutdown()
        return code

    results, prev = [], node.samples[-1][1:]
    for i, (label, x, y, z, yaw) in enumerate(DEFAULT_STEPS):
        if i > 0 and not node.set_pose(x, y, z, yaw):
            print(f"ERROR: /set_pose call failed for step '{label}'")
            return 2
        first, first_yaw = len(node.samples), len(node.yaws)
        t_start = node.now()
        if not node.spin_until_sim(t_start + args.hold, wall(args.hold)):
            print(f"ERROR: sim time stopped advancing during step '{label}'")
            return 2
        seg = node.samples[first:]
        results.append((label, (x, y, z), yaw, *step_metrics(seg, prev, (x, y, z), args.tol),
                        *yaw_metrics(node.yaws[first_yaw:], yaw, args.yaw_tol)))
        prev = (x, y, z)

    write_csv(node, args)

    ok = all(r[3] <= args.tol and r[7] <= args.yaw_tol for r in results)
    flown = node.samples[-1][0] - node.samples[0][0]
    mpc_rate = node.cmd_count / flown if flown > 0 else 0.0
    print(f"\nMPC tracking test ({args.hold:g} s per step, tolerance {args.tol:g} m / {args.yaw_tol:g} deg)")
    print(f"{'step':<18}{'target (E,N,U) yaw':<24}{'final err':>10}{'settle':>8}{'overshoot':>10}{'rms':>8}"
          f"{'yaw err':>9}{'yaw settle':>11}")
    for label, tgt, yaw, final_err, settle, overshoot, rms, yaw_err, yaw_settle in results:
        settle_s = f"{settle:.1f}s" if settle is not None else "never"
        yaw_settle_s = f"{yaw_settle:.1f}s" if yaw_settle is not None else "never"
        fail = final_err > args.tol or yaw_err > args.yaw_tol
        target = f"({tgt[0]:g}, {tgt[1]:g}, {tgt[2]:g}) {yaw:g}"
        print(f"{label:<18}{target:<24}{final_err:>9.3f}m{settle_s:>8}{overshoot:>9.2f}m{rms:>7.3f}m"
              f"{yaw_err:>8.1f}°{yaw_settle_s:>11}{'  FAIL' if fail else ''}")
    note = "" if mpc_rate >= 45 else "  (below its 50 Hz: the MPC is not keeping up with the sim speed)"
    print(f"MPC command rate: {mpc_rate:.1f} Hz in sim time{note}")
    print(f"RESULT: {'PASS' if ok else 'FAIL'}")
    node.destroy_node()
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
