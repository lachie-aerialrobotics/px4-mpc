#!/usr/bin/env python3
"""Fly the quadrotor MPC through a sequence of ENU setpoints and report tracking metrics.

Expects PX4 SITL (armed, Offboard), the XRCE agent and the mpc_quadrotor node to be running
(test_mpc_headless.sh sets all of that up). Times are the messages' PX4 timestamps, which with
UXRCE_DDS_SYNCT=0 are PX4's own clock, i.e. Gazebo sim time (at any --speed).

Exit code: 0 if every step ends within --tol metres and --yaw-tol degrees of its setpoint,
1 otherwise, 2 on setup errors.

--trajectory joystick: the MPC must run with trajectory:=joystick. After takeoff, sends stick
steps to PX4 as MAVLink MANUAL_CONTROL (as QGC would; pymavlink on PX4's offboard link, udp
14540): full forward, full right, full climb, each held --stick-time s then released for
--release-time s. Reports per step: time to 90% of the commanded speed, cross-axis drift while
moving, distance travelled after release, overshoot (travel back after stopping), and drift in
the last 2 s of the release. Informational (always PASS unless something fails to run).

--set NAME=VALUE (repeatable): set MPC node parameters before flying (e.g. --set max_rate=1.0).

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
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Path
from std_msgs.msg import String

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
    def __init__(self, node_name="mpc_quadrotor"):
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
        self.param_client = self.create_client(SetParameters, f"/px4_mpc/{node_name}/set_parameters")
        # The MPC's current reference point and heading (sim-time stamped).
        self.create_subscription(Marker, "/px4_mpc/reference", self.on_ref, 50)
        self.refs = []     # (t [s], x, y, z, yaw deg)
        self.samples = []  # (t [s], x, y, z) in ENU; t = PX4 timestamp (sim time)
        self.vels = []     # (t [s], vx, vy, vz) in ENU
        self.yaws = []     # (t [s], yaw deg) in ENU
        self.armed = False
        self.tilts = []    # (t [s], tilt deg)
        # Whale follow (--whale-test): lock status changes, the circle centre, the true whale.
        self.create_subscription(String, "/px4_mpc/whale_lock", self.on_lock, 10)
        self.create_subscription(Path, "/px4_mpc/target_track", self.on_track, 10)
        self.create_subscription(PoseArray, "/whale_sim/truth", self.on_truth, 10)
        self.lock = []     # (t, status) on change
        self.circle = None  # (x, y) latest circle centre
        self.whale = None   # (x, y, heading) latest true centre and heading of the first whale

    def on_lock(self, msg):
        if not self.lock or self.lock[-1][1] != msg.data:
            self.lock.append((self.now() or 0.0, msg.data))

    def on_track(self, msg):
        if msg.poses:
            p = msg.poses[-1].pose.position
            self.circle = (p.x, p.y)

    def on_truth(self, msg):
        if msg.poses:
            p, o = msg.poses[0].position, msg.poses[0].orientation
            self.whale = (p.x, p.y, 2.0 * math.atan2(o.z, o.w))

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
        self.vels.append((msg.timestamp * 1e-6, float(msg.vy), float(msg.vx), float(-msg.vz)))

    def on_att(self, msg):
        # PX4 attitude (NED/FRD) -> ENU/FLU, as the MPC and the visualizer do; then its yaw.
        q = msg.q
        w, x, y, z = q[0] + q[3], q[1] + q[2], q[1] - q[2], q[0] - q[3]
        n = math.sqrt(w * w + x * x + y * y + z * z)  # this conversion has norm sqrt(2): normalise,
        w, x, y, z = w / n, x / n, y / n, z / n        # or the yaw formula below is wrong away from 0/180
        yaw = math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
        self.yaws.append((msg.timestamp * 1e-6, yaw))
        self.tilts.append((msg.timestamp * 1e-6,
                           math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))))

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


# Aggressive stick sequence (pitch, roll, throttle, yaw in -1..1; seconds): climb to ~8 m, then
# fast reversals and yaw, as in the flight where the ground-target MPC ran away (2026-12-10).
AGGRESSIVE = [((0, 0, 1, 0), 5.0), ((0, 0, 0, 0), 2.0),
              ((1, 0, 0, 0), 2.0), ((-1, 0, 0, 0), 2.0), ((0, 1, 0, 0), 1.5), ((0, -1, 0, 0), 1.5),
              ((1, 0, 0, 1), 2.0), ((0, 0, 0, 0), 3.0),
              ((1, 1, 0, 1), 3.0), ((-1, -1, 0, -1), 3.0), ((0, 0, 0, 0), 5.0)]


def stick_script(node, args, sticks, fly, stop, th):
    """Fly AGGRESSIVE; FAIL if the vehicle drops below 1 m, ends up > 100 m from the start or has
    not settled at the end (> 0.5 m travel in the last 2 s)."""
    try:
        fly(6.0)
        p0 = node.samples[-1][1:]
        t0 = node.now()
        for (pitch, roll, thr, yaw), dur in AGGRESSIVE:
            sticks[:] = [int(1000 * pitch), int(1000 * roll), int(500 + 500 * thr), int(1000 * yaw)]
            fly(dur)
        sticks[:] = [0, 0, 500, 0]
    except RuntimeError as e:
        print(f"ERROR: {e}")
        return 2
    finally:
        stop.set()
        th.join(timeout=1.0)
    flown = [s for s in node.samples if s[0] >= t0]
    far = max(math.dist(s[1:3], p0[0:2]) for s in flown)
    low = min(s[3] for s in flown[int(len(flown) * 0.2):])  # after the climb has started
    top = max(s[3] for s in flown)
    last2 = [s for s in flown if s[0] >= flown[-1][0] - 2.0]
    settle = math.dist(last2[0][1:], last2[-1][1:])
    ok = far < 100.0 and low > 1.0 and settle < 0.5
    print(f"\nstick script (aggressive, {sum(d for _, d in AGGRESSIVE):g} s): max distance from start "
          f"{far:.1f} m, altitude {low:.1f}..{top:.1f} m, travel in the last 2 s {settle:.2f} m")
    print("RESULT: " + ("PASS" if ok else "FAIL (ran away, dropped or not settled)"))
    return 0 if ok else 1


def whale_test(node, args, sticks, fly, stop, th):
    """Whale follow, with whale_sim scenario 'pass' (one whale heading east at 1.5 m/s along
    y = 1, starting once the vehicle is above 6 m): climb to ~8 m, hands off until the circle
    locks on, track 25 s, then full right stick 2 s (must release), hands off 8 s (must not
    re-lock: that whale is blocked until the circle has left it).
    PASS: locks on, circle within 1.5 m of its spot on the whale (where it was at the lock, in
    the whale's frame) on average (3 m max) from 5 s after the lock, releases within 1 s, no
    re-lock, tilt under 15 deg while tracking (the release itself is
    full stick, i.e. base joystick behaviour)."""
    def locked():
        return bool(node.lock) and node.lock[-1][1].startswith('locked')
    try:
        fly(6.0)
        sticks[:] = [0, 0, 1000, 0]
        fly(5.0)
        sticks[:] = [0, 0, 500, 0]
        t0 = node.now()
        t_quiet = t0
        if args.whale_busy:
            # Busy pilot: flies to the whale until the circle is within 4 m of it, then hands
            # off: how long until it locks?
            # Chase the whale: full stick when far, easing off within 20 m (as a pilot slowing
            # down to line up). Heading east: forward = +E, right = -N.
            while node.now() < t0 + 45.0 and not (
                    node.circle and node.whale and math.dist(node.circle, node.whale[:2]) < 4.0):
                if node.circle and node.whale:
                    dx = node.whale[0] - node.circle[0]
                    dy = node.whale[1] - node.circle[1]
                    sticks[:] = [int(1000 * max(-1.0, min(1.0, dx / 20.0))),
                                 int(-1000 * max(-1.0, min(1.0, dy / 20.0))), 500, 0]
                fly(0.1)
            sticks[:] = [0, 0, 500, 0]
            t_quiet = node.now()
        while not locked() and node.now() < t0 + 45.0:
            fly(0.2)
        if not locked():
            print(f"whale test: no lock within 45 s (status {node.lock[-3:]})")
            print("RESULT: FAIL (no lock)")
            return 1
        t_lock = node.now()
        # The spot on the whale where the circle was at lock (whale frame, from the truth): the
        # circle should hold it.
        wx, wy, wh = node.whale
        dx, dy = node.circle[0] - wx, node.circle[1] - wy
        spot = (math.cos(wh) * dx + math.sin(wh) * dy, -math.sin(wh) * dx + math.cos(wh) * dy)
        errs, inside, spot_errs = [], [], []
        while node.now() < t_lock + args.whale_track_time:
            fly(0.2)
            if node.now() > t_lock + 5.0 and node.circle and node.whale:
                wx, wy, wh = node.whale
                dx, dy = node.circle[0] - wx, node.circle[1] - wy
                u = math.cos(wh) * dx + math.sin(wh) * dy
                v = -math.sin(wh) * dx + math.cos(wh) * dy
                errs.append(math.hypot(dx, dy))
                sx = wx + math.cos(wh) * spot[0] - math.sin(wh) * spot[1]
                sy = wy + math.sin(wh) * spot[0] + math.cos(wh) * spot[1]
                spot_errs.append(math.dist(node.circle, (sx, sy)))
                inside.append((u / 3.5) ** 2 + (v / 1.4) ** 2 <= 1.0)  # scale 1.4: 7 m x 2.8 m
        tilt_track = max(a for t, a in node.tilts if t_lock + 5.0 <= t)
        sticks[:] = [0, 1000, 500, 0]
        t_rel = node.now()
        fly(2.0)
        released = [t for t, s in node.lock if t >= t_rel and not s.startswith('locked')]
        sticks[:] = [0, 0, 500, 0]
        fly(8.0)
        relock = [t for t, s in node.lock if t > t_rel + 2.0 and s.startswith('locked')]
    except RuntimeError as e:
        print(f"ERROR: {e}")
        return 2
    finally:
        stop.set()
        th.join(timeout=1.0)
    mean_err = sum(spot_errs) / len(spot_errs) if spot_errs else float('inf')
    max_err = max(spot_errs) if spot_errs else float('inf')
    centre_err = sum(errs) / len(errs) if errs else float('inf')
    t_release = released[0] - t_rel if released else None
    tilt_max = max(a for t, a in node.tilts if t >= t0)
    if args.whale_busy:
        print(f"\nwhale test (busy pilot): locked {t_lock - t_quiet:.1f} s after the sticks were "
              f"centred over the whale")
    print(f"\nwhale test: locked {t_lock - t0:.1f} s after the climb; circle to whale centre "
          f"mean {centre_err:.2f} m; circle to its spot on the whale (where it locked) "
          f"mean {mean_err:.2f} m, max {max_err:.2f} m, centre on the whale "
          f"{100.0 * sum(inside) / max(len(inside), 1):.0f}% (5..{args.whale_track_time:g} s "
          f"after the lock); tilt while "
          f"tracking {tilt_track:.0f} deg, overall {tilt_max:.0f} deg; released "
          + (f"{t_release:.2f} s after the stick" if t_release is not None else "NOT")
          + f"; re-locks {len(relock)}")
    print("lock status changes:", ", ".join(f"{t - t0:.1f}s {s}" for t, s in node.lock if t >= t0))
    flown = node.samples[-1][0] - node.samples[0][0]
    print(f"MPC command rate: {node.cmd_count / flown:.1f} Hz in sim time")
    ok = (mean_err < 1.5 and max_err < 3.0 and t_release is not None and t_release < 1.0
          and not relock and tilt_track < 15.0)
    print("RESULT: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


def joystick_test(node, args, wall):
    """Stick steps via MAVLink MANUAL_CONTROL; see the module docstring."""
    from pymavlink import mavutil
    import threading

    conn = mavutil.mavlink_connection("udpin:0.0.0.0:14540", source_system=255, source_component=190)
    if conn.wait_heartbeat(timeout=30) is None:
        print("ERROR: no MAVLink heartbeat on 14540")
        return 2
    sticks = [0, 0, 500, 0]  # x pitch, y roll, z throttle (500 = centre), r yaw
    stop = threading.Event()

    def sender():  # 20 Hz wall, like a GCS
        while not stop.is_set():
            conn.mav.manual_control_send(conn.target_system, *sticks, 0)
            time.sleep(0.05)
    th = threading.Thread(target=sender, daemon=True)
    th.start()

    def fly(dur):
        if not node.spin_until_sim(node.now() + dur, wall(dur)):
            raise RuntimeError("sim time stopped advancing")

    # (label, sticks, axis (ENU unit), commanded speed). Yaw stays 0 (facing east): forward = +E,
    # right = -N, up = +U.
    max_speed, max_climb = args.joy_speed, args.joy_climb
    k = int(round(1000 * args.stick_level))
    steps = [("forward (pitch)", [k, 0, 500, 0], (1, 0, 0), max_speed),
             ("right (roll)", [0, k, 500, 0], (0, -1, 0), max_speed),
             ("climb (throttle)", [0, 0, 1000, 0], (0, 0, 1), max_climb)]
    results = []
    if args.stick_script:
        return stick_script(node, args, sticks, fly, stop, th)
    if args.whale_test:
        return whale_test(node, args, sticks, fly, stop, th)
    try:
        fly(6.0)  # take off and settle with centred sticks (also releases the throttle gate)
        for label, st, axis, vcmd in steps:
            p0 = node.samples[-1][1:]
            t_on = node.now()
            sticks[:] = st
            fly(args.stick_time)
            t_off = node.now()
            p_off = node.samples[-1][1:]
            sticks[:] = [0, 0, 500, 0]
            fly(args.release_time)
            t_end = node.now()

            def along(p):
                return sum((a - b) * c for a, b, c in zip(p, p0, axis))

            def cross(p):
                d = [a - b for a, b in zip(p, p0)]
                al = sum(x * c for x, c in zip(d, axis))
                return math.sqrt(max(0.0, sum(x * x for x in d) - al * al))
            vel_on = [v for v in node.vels if t_on <= v[0] <= t_off]
            t90 = next((v[0] - t_on for v in vel_on if sum(a * c for a, c in zip(v[1:], axis)) >= 0.9 * vcmd), None)
            moving = [s for s in node.samples if t_on <= s[0] <= t_off]
            after = [s for s in node.samples if t_off <= s[0] <= t_end]
            max_along = max(along(s[1:]) for s in after)
            final = along(after[-1][1:])
            last2 = [s for s in after if s[0] >= t_end - 2.0]
            results.append((label, vcmd, t90, max(cross(s[1:]) for s in moving),
                            max_along - along(p_off), max_along - final,
                            math.dist(last2[0][1:], last2[-1][1:]), max(cross(s[1:]) for s in after)))
    except RuntimeError as e:
        print(f"ERROR: {e}")
        return 2
    finally:
        stop.set()
        th.join(timeout=1.0)

    flown = node.samples[-1][0] - node.samples[0][0]
    mpc_rate = node.cmd_count / flown if flown > 0 else 0.0
    print(f"\nMPC joystick test: full stick {args.stick_time:g} s, release {args.release_time:g} s "
          f"(commanded {max_speed:g} m/s horizontal, {max_climb:g} m/s climb)")
    print(f"{'step':<18}{'t90':>7}{'cross (moving)':>16}{'travel after release':>22}{'overshoot':>11}"
          f"{'drift last 2s':>15}{'cross (after)':>15}")
    for label, vcmd, t90, cm, trav, over, drift, ca in results:
        t90s = f"{t90:.2f}s" if t90 is not None else "never"
        print(f"{label:<18}{t90s:>7}{cm:>15.3f}m{trav:>21.3f}m{over:>10.3f}m{drift:>14.3f}m{ca:>14.3f}m")
    note = "" if mpc_rate >= 45 else "  (below its 50 Hz: the MPC is not keeping up with the sim speed)"
    print(f"MPC command rate: {mpc_rate:.1f} Hz in sim time{note}")
    print("RESULT: PASS")
    return 0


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
    ap.add_argument("--trajectory", choices=["steps", "circle", "joystick"], default="steps")
    ap.add_argument("--stick-script", action="store_true",
                    help="joystick: fly the AGGRESSIVE stick sequence instead of the steps")
    ap.add_argument("--stick-time", type=float, default=3.0, help="joystick: seconds of full stick")
    ap.add_argument("--release-time", type=float, default=6.0, help="joystick: seconds after release")
    ap.add_argument("--whale-test", action="store_true",
                    help="joystick: whale follow test (needs mpc_ground_target with whales:=true "
                         "whale_scenario:=pass)")
    ap.add_argument("--whale-busy", action="store_true",
                    help="whale test: fly to the whale (full stick when far) until the circle is "
                         "within 4 m of it, then hands off (time to lock)")
    ap.add_argument("--whale-track-time", type=float, default=25.0,
                    help="whale test: seconds to follow before the release")
    ap.add_argument("--joy-speed", type=float, default=2.0,
                    help="joystick: horizontal speed the stick steps command (for t90)")
    ap.add_argument("--stick-level", type=float, default=1.0,
                    help="joystick: horizontal stick deflection of the steps (0..1)")
    ap.add_argument("--joy-climb", type=float, default=1.0, help="joystick: MPC joystick_max_climb")
    ap.add_argument("--node", default="mpc_quadrotor",
                    help="MPC node name (mpc_ground_target for the ground-target MPC)")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE",
                    help="set an MPC node parameter before flying (repeatable)")
    ap.add_argument("--radius", type=float, default=2.0, help="circle radius [m] (default 2)")
    ap.add_argument("--circle-speed", type=float, default=1.0, help="circle speed [m/s] (default 1)")
    ap.add_argument("--laps", type=float, default=2.0, help="laps after the speed ramp (default 2)")
    ap.add_argument("--ramp", type=float, default=3.0,
                    help="seconds excluded from the metrics after the circle starts (default 3)")
    ap.add_argument("--yaw-mode", choices=["fixed", "tangent"], default="fixed")
    ap.add_argument("--clockwise", action="store_true")
    args = ap.parse_args()

    rclpy.init()
    node = Tracker(args.node)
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

    if args.set:
        values = {}
        for item in args.set:
            name, _, v = item.partition("=")
            values[name] = {"true": True, "false": False}.get(v.lower(), v)
            try:
                values[name] = float(v)
            except ValueError:
                pass
        if not node.param_client.wait_for_service(timeout_sec=10.0) or not node.set_params(**values):
            print(f"ERROR: could not set {args.set}")
            return 2
        print(f"set: {values}")

    if args.trajectory in ("circle", "joystick"):
        code = (circle_test if args.trajectory == "circle" else joystick_test)(node, args, wall)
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
