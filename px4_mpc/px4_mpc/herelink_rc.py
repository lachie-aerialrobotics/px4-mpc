#!/usr/bin/env python3
"""The Herelink controller's sticks, switches and gimbal wheel in the simulation.

The Herelink, in dual control as the secondary of this PC (scripts/herelink_bridge.py on Windows
advertises the PC as a main and forwards the packets here), sends what its air unit would put on
its two SBUS outputs: type 32 = SBUS1 (to the flight controller), type 33 = SBUS2 (to the
gimbal), ~25 Hz each. This node:
  * converts SBUS1 to PWM exactly as PX4's SBUS driver does (us = sbus * 0.625 + 874) and sends it
    to PX4 as RC input (MAVLink RC_CHANNELS_OVERRIDE, to the SITL's onboard payload port, which
    nothing else uses: PX4 latches the first sender of a UDP port as its partner). PX4 then
    applies the real drone's RC calibration and mapping (rc_params, from its parameter export, RC only like the real drone:
    sticks, flight mode switch, kill and return switches, RC loss), so the sim flies like the real
    drone. If the Herelink stops sending, so does this node: PX4 sees RC loss, as for real;
  * publishes SBUS1 and SBUS2 (raw SBUS values) on /herelink/sbus1 and /herelink/sbus2: siyi_sim
    steers the gimbal from SBUS2 like the real SIYI, whose SBUS input comes straight from the air
    unit;
  * holds the Herelink's telemetry and video back until PX4's preflight checks pass (so it doesn't
    announce PX4's boot-time warnings) and, with ready_file, until that file exists
    (auto_fly.sh writes it once the drone hovers at its start altitude, so the pilot picks the
    drone up in flight); RC is forwarded throughout, since PX4 needs it to pass its checks;
  * once the bridge reports the Herelink's address ("HLIP <ip>" packets), opens a PX4 MAVLink
    link to its QGC (PX4 UDP telemetry_port <-> Herelink 14550, telemetry_mode streams), so
    the Herelink shows the vehicle and its buttons (e.g. toggle arm) reach PX4. WSL reaches the
    LAN through Windows' NAT, which also lets the replies back;
  * relays the video sent to 127.0.0.2:video_port (remora's overlay, run_remora.sh --herelink;
    not 127.0.0.1, where launch_sim.sh --no-video parks PX4's plain Gazebo camera stream)
    to the Herelink's UDP 5600 (in its QGC: video source UDP h.264, port 5600) and, with
    video_to_host, to the laptop's QGC too.
Parameters: port (16666, from the bridge), px4_mavlink (127.0.0.1:14280), rc_params (file of
"NAME VALUE" lines; '' = leave PX4's), px4_bin (PX4's px4-* client commands, to set them),
telemetry_port (14590; 0 = no telemetry), telemetry_mode ('' = PX4's normal streams, as the
laptop QGC gets; or a PX4 mavlink -m mode, e.g. minimal; PX4 has no mode named normal), ready_file ('' = only wait for
the preflight checks), ready_timeout (300 s: open anyway after this), video_listen (127.0.0.2), video_port (5600; 0 = no relay), video_to_host (true).
"""
import os
import socket
import subprocess
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, UInt16MultiArray

os.environ['MAVLINK20'] = '1'  # MAVLink 2: RC_CHANNELS_OVERRIDE with 18 channels (MAVLink 1: 8)
from pymavlink import mavutil  # noqa: E402

try:
    from ament_index_python.packages import get_package_share_directory
    DEFAULT_PARAMS = os.path.join(get_package_share_directory('px4_mpc'), 'remora_rc.params')
except Exception:
    DEFAULT_PARAMS = ''
DEFAULT_BIN = os.path.join(os.environ.get('PX4_DIR', os.path.expanduser('~/px4_ws/PX4-remora-wt')),
                           'build/px4_sitl_default/bin')


def decode_sbus(s):
    """16 channels (11 bits each) of an SBUS channel block."""
    def F(v, k):
        return (v >> k) & 0x7FF
    return [F(s[0] | s[1] << 8, 0), F(s[1] | s[2] << 8, 3), F(s[2] | s[3] << 8 | s[4] << 16, 6),
            F(s[4] | s[5] << 8, 1), F(s[5] | s[6] << 8, 4), F(s[6] | s[7] << 8 | s[8] << 16, 7),
            F(s[8] | s[9] << 8, 2), F(s[9] | s[10] << 8, 5),
            F(s[11] | s[12] << 8, 0), F(s[12] | s[13] << 8, 3),
            F(s[13] | s[14] << 8 | s[15] << 16, 6), F(s[15] | s[16] << 8, 1),
            F(s[16] | s[17] << 8, 4), F(s[17] | s[18] << 8 | s[19] << 16, 7),
            F(s[19] | s[20] << 8, 2), F(s[20] | s[21] << 8, 5)]


def sbus_to_us(v):
    """PX4's SBUS scaling (src/lib/rc/sbus.cpp): 200..1800 -> 1000..2000 us."""
    return int(v * 0.625 + 874)


class HerelinkRc(Node):
    def __init__(self):
        super().__init__('herelink_rc')
        port = self.declare_parameter('port', 16666).value
        host, mport = self.declare_parameter('px4_mavlink', '127.0.0.1:14280').value.split(':')
        self.rc_params = self.declare_parameter('rc_params', DEFAULT_PARAMS).value
        self.px4_bin = self.declare_parameter('px4_bin', DEFAULT_BIN).value
        self.telemetry_port = self.declare_parameter('telemetry_port', 14590).value
        self.telemetry_mode = self.declare_parameter('telemetry_mode', '').value
        self.video_listen = self.declare_parameter('video_listen', '127.0.0.2').value
        self.video_port = self.declare_parameter('video_port', 5600).value
        self.video_to_host = self.declare_parameter('video_to_host', True).value
        self.ready_file = os.path.expanduser(self.declare_parameter('ready_file', '').value)
        self.ready_timeout = self.declare_parameter('ready_timeout', 300.0).value
        self.gcs_ready = threading.Event()  # telemetry and video may go to the Herelink
        self.herelink_ip = None
        self.px4_ready = threading.Event()
        self.pub1 = self.create_publisher(UInt16MultiArray, '/herelink/sbus1', 10)
        self.pub2 = self.create_publisher(UInt16MultiArray, '/herelink/sbus2', 10)
        # [frames/s, kbit/s, sent (1) or held (0)] of remora's video, once a second (sim_status)
        self.video_pub = self.create_publisher(Float32MultiArray, '/herelink/video_stats', 10)
        self.mav = mavutil.mavlink_connection(f'udpout:{host}:{mport}', source_system=255,
                                              source_component=190)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', port))
        self.sock.settimeout(0.5)
        self.running = True
        self.create_timer(1.0, self.heartbeat)
        threading.Thread(target=self.receive, daemon=True).start()
        threading.Thread(target=self.setup_px4, daemon=True).start()
        if self.video_port:
            threading.Thread(target=self.relay_video, daemon=True).start()
        self.get_logger().info(f'Herelink RC: listening on UDP {port}, RC to PX4 at {host}:{mport}')

    def heartbeat(self):
        self.mav.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                    mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def px4(self, *args):
        return subprocess.run([os.path.join(self.px4_bin, 'px4-' + args[0]), *args[1:]],
                              capture_output=True, text=True, timeout=10)

    def setup_px4(self):
        while self.running:  # wait for PX4
            try:
                if self.px4('param', 'show', 'SYS_AUTOSTART').returncode == 0:
                    break
            except (OSError, subprocess.TimeoutExpired):
                pass
            time.sleep(2.0)
        if self.rc_params:
            self.apply_params()
        self.px4_ready.set()
        self.wait_until_ready()
        self.gcs_ready.set()
        if self.herelink_ip:
            self.start_telemetry(self.herelink_ip)

    def wait_until_ready(self):
        """Until PX4's preflight checks pass and the ready_file (if any) exists."""
        deadline = time.monotonic() + self.ready_timeout
        what = 'preflight checks' + (f' and {self.ready_file}' if self.ready_file else '')
        self.get_logger().info(f'Herelink telemetry and video held until {what}')
        while self.running and time.monotonic() < deadline:
            try:
                status = self.px4('listener', 'vehicle_status').stdout
            except (OSError, subprocess.TimeoutExpired):
                status = ''
            preflight = 'pre_flight_checks_pass: True' in status
            if preflight and (not self.ready_file or os.path.exists(self.ready_file)):
                return
            time.sleep(1.0)
        if self.running:
            self.get_logger().warn(f'still waiting for {what} after {self.ready_timeout:.0f} s: '
                                   'opening telemetry and video anyway')

    def start_telemetry(self, ip):
        """PX4 MAVLink link to the Herelink's QGC."""
        if not self.telemetry_port:
            return
        port = str(self.telemetry_port)
        self.px4('mavlink', 'stop', '-u', port)  # a link from an earlier run, or to an old address
        time.sleep(1.0)
        mode = ['-m', self.telemetry_mode] if self.telemetry_mode else []
        r = self.px4('mavlink', 'start', '-u', port, '-o', '14550', '-t', ip, '-r', '400000', *mode)
        if r.returncode == 0:
            self.get_logger().info(f'telemetry: PX4 UDP {port} <-> Herelink QGC {ip}:14550 '
                                   f'({self.telemetry_mode or "default"} streams)')
        else:
            self.get_logger().error(f'telemetry link to {ip} failed: {r.stdout}{r.stderr}')

    def on_herelink_ip(self, ip):
        if ip == self.herelink_ip:
            return
        self.herelink_ip = ip
        self.get_logger().info(f'Herelink at {ip}' + (f', video relayed to {ip}:5600'
                                                       if self.video_port else ''))
        if self.gcs_ready.is_set():
            threading.Thread(target=self.start_telemetry, args=(ip,), daemon=True).start()

    def relay_video(self):
        """remora's overlay (RTP H.264) -> the Herelink, and the laptop's QGC."""
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            rx.bind((self.video_listen, self.video_port))
        except OSError as e:
            self.get_logger().error(f'video relay: cannot bind {self.video_listen}:{self.video_port}: {e}')
            return
        rx.settimeout(0.5)
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        host = None
        if self.video_to_host:
            try:  # the Windows host (WSL2's default gateway)
                host = subprocess.run(['ip', 'route', 'show', 'default'], capture_output=True,
                                      text=True).stdout.split()[2]
            except (OSError, IndexError):
                pass
        frames = nbytes = 0
        t0 = time.monotonic()
        while self.running:
            now = time.monotonic()
            if now - t0 >= 1.0:
                m = Float32MultiArray()
                m.data = [frames / (now - t0), nbytes * 8e-3 / (now - t0),
                          1.0 if self.gcs_ready.is_set() else 0.0]
                self.video_pub.publish(m)
                frames = nbytes = 0
                t0 = now
            try:
                b = rx.recv(65536)
            except socket.timeout:
                continue
            nbytes += len(b)
            if len(b) > 1 and b[1] & 0x80:  # RTP marker: the last packet of a frame
                frames += 1
            if not self.gcs_ready.is_set():
                continue
            for dst in (self.herelink_ip, host):
                if dst:
                    try:
                        tx.sendto(b, (dst, 5600))
                    except OSError:
                        pass

    def apply_params(self):
        """Set the real drone's RC parameters in the SITL."""
        try:
            params = [ln.split()[:2] for ln in open(self.rc_params)
                      if ln.strip() and not ln.startswith('#')]
        except OSError as e:
            self.get_logger().error(f'cannot read rc_params {self.rc_params}: {e}')
            return
        cmd = os.path.join(self.px4_bin, 'px4-param')
        failed = []
        for name, value in params:
            r = subprocess.run([cmd, 'set', name, value], capture_output=True, text=True)
            if r.returncode != 0:
                failed.append(name)
        self.get_logger().info(f'real drone RC parameters set in PX4: {len(params) - len(failed)}'
                               f' of {len(params)}' + (f' (failed: {failed})' if failed else ''))

    def receive(self):
        streaming, n = False, 0
        while self.running:
            try:
                b, _ = self.sock.recvfrom(4096)
            except socket.timeout:
                if streaming:
                    self.get_logger().warn(f'Herelink stream stopped after {n} frames: PX4 will '
                                           'see RC loss')
                    streaming = False
                continue
            if b.startswith(b'HLIP '):
                self.on_herelink_ip(b[5:].decode(errors='replace').strip())
                continue
            if len(b) < 25 or b[0] not in (32, 33):
                continue
            try:
                self.on_frame(b)
            except Exception as e:  # keep receiving
                self.get_logger().error(f'bad Herelink frame: {e}', throttle_duration_sec=5.0)
            if b[0] == 32 and not streaming:
                self.get_logger().info('Herelink stream received: RC to PX4')
                streaming, n = True, 0
            n += b[0] == 32

    def on_frame(self, b):
        ch = decode_sbus(b[3:25])
        if b[0] == 32:
            us = [sbus_to_us(v) for v in ch]
            self.mav.mav.rc_channels_override_send(1, 1, *us, 0, 0)
            self.pub1.publish(UInt16MultiArray(data=ch))
        else:
            self.pub2.publish(UInt16MultiArray(data=ch))


def main(args=None):
    rclpy.init(args=args)
    node = HerelinkRc()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.running = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
