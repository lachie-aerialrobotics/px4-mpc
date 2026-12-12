#!/usr/bin/env python3
"""Sim status board: a terminal dashboard (the demo window's first tab) and the dart log.

Shows, redrawn twice a second:
  * simulation: Gazebo sim time, real-time factor, paused; host CPU, Gazebo's CPU, memory;
  * video: frame rates of the Gazebo gimbal camera and of remora's overlay video going to the
    Herelink (herelink_rc counts its RTP frames), with its bitrate; remora's HUD rate;
  * vehicle (PX4 over uXRCE-DDS): flight mode, armed, battery, altitude, radar altitude, speed,
    heading, GPS fix;
  * controller: Herelink sticks (SBUS rate), whether its telemetry and video are released, the
    safety (red reticle when off), trigger and spool channels, the gimbal pitch;
  * whales: count and the nearest one;
  * darts (whale_sim's /darts/events): fired, whale hits (head / body / tail), misses (how far
    from the nearest whale), shots the tether stopped short, hit rate, and each landing's
    distance from remora's straight-line aim point; the latest events; PX4's latest messages.
Every dart outcome is appended to ~/px4_ws/dart_log.csv.

Loading banner (top line) until the sim is ready to fly: Gazebo, PX4, preflight checks (EKF,
sensors), then whatever `expect` lists (comma separated): whales (whale_sim's spawned file),
ripples (sea_ripples' file), climb (the auto takeoff to the start altitude, ending in Position
mode with the Herelink released: ready_file), video (remora's video reaching the Herelink).
launch_mpc_demo.sh sets `expect` from its options.
"""
import csv
import json
import math
import os
import shutil
import sys
import time
from collections import deque

os.environ.setdefault('PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION', 'python')

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from std_msgs.msg import Float32MultiArray, String, UInt16MultiArray  # noqa: E402
from geometry_msgs.msg import PoseArray, Vector3  # noqa: E402
from sensor_msgs.msg import Range  # noqa: E402
from px4_msgs.msg import (VehicleStatus, BatteryStatus, VehicleLocalPosition,  # noqa: E402
                          SensorGps)

try:
    from mavros_msgs.msg import RCIn, StatusText
except ImportError:
    RCIn = StatusText = None
try:
    from remora_msgs.msg import HUD
except ImportError:
    HUD = None
try:
    import psutil
except ImportError:
    psutil = None
try:
    from gz.transport13 import Node as GzNode
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    from gz.msgs10.camera_info_pb2 import CameraInfo
except Exception:  # noqa: BLE001
    GzNode = None

NAV = {0: 'MANUAL', 1: 'ALTITUDE', 2: 'POSITION', 3: 'MISSION', 4: 'HOLD', 5: 'RETURN',
       10: 'ACRO', 12: 'DESCEND', 13: 'TERMINATION', 14: 'OFFBOARD', 15: 'STABILIZED',
       17: 'TAKEOFF', 18: 'LAND', 19: 'FOLLOW', 20: 'PRECISION LAND', 21: 'ORBIT'}
FIX = {0: 'no GPS', 1: 'no fix', 2: '2D', 3: '3D', 4: 'DGPS', 5: 'RTK float', 6: 'RTK fixed'}

R, G, Y, C, DIM, B, X = ('\033[31m', '\033[32m', '\033[33m', '\033[36m', '\033[2m', '\033[1m',
                         '\033[0m')


class Rate:
    """Messages per second over the last few seconds."""

    def __init__(self, window=3.0):
        self.t = deque()
        self.window = window

    def tick(self):
        self.t.append(time.monotonic())

    def hz(self):
        now = time.monotonic()
        while self.t and now - self.t[0] > self.window:
            self.t.popleft()
        if len(self.t) < 2:
            return 0.0
        return (len(self.t) - 1) / max(self.t[-1] - self.t[0], 1e-6)


class SimStatus(Node):
    def __init__(self):
        super().__init__('sim_status')
        self.world = self.declare_parameter('world', 'sea').value
        self.model = self.declare_parameter('model', 'x500_siyi_0').value
        self.ready_file = os.path.expanduser(
            self.declare_parameter('ready_file', '~/px4_ws/.sim_airborne').value)
        self.log_path = os.path.expanduser(
            self.declare_parameter('dart_log', '~/px4_ws/dart_log.csv').value)
        self.safety_ch = self.declare_parameter('safety_channel', 14).value
        self.spool_ch = self.declare_parameter('spool_channel', 15).value
        self.trigger_ch = self.declare_parameter('trigger_channel', 16).value
        self.threshold = self.declare_parameter('threshold', 1900).value
        self.expect = [e.strip() for e in
                       self.declare_parameter('expect', '').value.split(',') if e.strip()]
        self.whales_file = os.path.expanduser(
            self.declare_parameter('whales_file', '~/px4_ws/.whales_spawned').value)
        self.ripples_file = os.path.expanduser(
            self.declare_parameter('ripples_file', '~/px4_ws/.sea_ripples').value)
        from rcl_interfaces.msg import ParameterDescriptor
        self.start_alt = float(self.declare_parameter(  # the launcher may pass 20 or 20.5
            'start_alt', 20.0, ParameterDescriptor(dynamic_typing=True)).value)
        self.t_start = time.monotonic()
        self.t_ready = None

        self.started = time.strftime('%Y-%m-%d %H:%M:%S')
        self.stats = None          # (sim_time, rtf, paused, wall time received)
        self.rates = {k: Rate() for k in ('gzcam', 'hud', 'sbus', 'rc', 'px4')}
        self.status = self.battery = self.lpos = self.gps = None
        self.radar = None
        self.rc = None
        self.gimbal = None
        self.whales = []
        self.msgs = deque(maxlen=4)      # PX4 status texts
        self.events = deque(maxlen=8)    # dart event lines
        self.tally = dict(fired=0, hit=0, water=0, short=0)
        self.regions = dict(head=0, body=0, tail=0)
        self.aim_errs = []
        self.outcome = {}                # dart name -> resolved for the current shot
        self.proc = None

        sd = qos_profile_sensor_data
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.status_cb, sd)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status', self.status_cb, sd)
        self.create_subscription(BatteryStatus, '/fmu/out/battery_status',
                                 lambda m: setattr(self, 'battery', m), sd)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position',
                                 lambda m: setattr(self, 'lpos', m), sd)
        self.create_subscription(SensorGps, '/fmu/out/vehicle_gps_position',
                                 lambda m: setattr(self, 'gps', m), sd)
        self.create_subscription(Range, '/mavros/rangefinder', self.radar_cb, sd)
        self.video = None  # (fps, kbit/s, sent, received at)
        self.create_subscription(Float32MultiArray, '/herelink/video_stats', self.video_cb, 10)
        if HUD is not None:
            self.create_subscription(HUD, '/hud', lambda m: self.rates['hud'].tick(), 10)
        self.create_subscription(UInt16MultiArray, '/herelink/sbus1',
                                 lambda m: self.rates['sbus'].tick(), 10)
        if RCIn is not None:
            self.create_subscription(RCIn, '/mavros/rc/in', self.rc_cb, sd)
            self.create_subscription(StatusText, '/mavros/statustext/recv', self.text_cb, sd)
        self.create_subscription(Vector3, '/siyi/attitude',
                                 lambda m: setattr(self, 'gimbal', m), 10)
        self.create_subscription(PoseArray, '/whale_sim/truth',
                                 lambda m: setattr(self, 'whales', m.poses), 10)
        self.create_subscription(String, '/darts/events', self.dart_cb, 50)

        self.gz = None
        if GzNode is not None:
            self.gz = GzNode()
            self.gz.subscribe(WorldStatistics, f'/world/{self.world}/stats', self.stats_cb)
            cam = (f'/world/{self.world}/model/{self.model}/link/siyi_camera_link/sensor/camera/'
                   'camera_info')
            self.gz.subscribe(CameraInfo, cam, lambda m: self.rates['gzcam'].tick())

        new = not os.path.exists(self.log_path)
        self.log_file = open(self.log_path, 'a', newline='')
        self.csv = csv.writer(self.log_file)
        if new:
            self.csv.writerow(['wall_time', 'sim_time', 'dart', 'outcome', 'x', 'y', 'whale',
                               'region', 'miss_m', 'aim_error_m', 'whale_depth_m'])
        self.create_timer(0.5, self.draw)
        sys.stdout.write('\033[?25l\033[2J')  # hide the cursor, clear

    # --- inputs ---
    def stats_cb(self, m):
        self.stats = (m.sim_time.sec + m.sim_time.nsec * 1e-9, m.real_time_factor, m.paused,
                      time.monotonic())

    def video_cb(self, m):
        if len(m.data) >= 3:
            self.video = (m.data[0], m.data[1], m.data[2] > 0.5, time.monotonic())

    def status_cb(self, m):
        self.status = m
        self.rates['px4'].tick()

    def radar_cb(self, m):
        self.radar = m.range if m.min_range <= m.range <= m.max_range else None

    def rc_cb(self, m):
        self.rc = (list(m.channels), time.monotonic())
        self.rates['rc'].tick()

    def text_cb(self, m):
        sev = 'ERR' if m.severity <= 3 else 'WARN' if m.severity == 4 else 'info'
        self.msgs.append((time.strftime('%H:%M:%S'), sev, m.text))

    def dart_cb(self, msg):
        try:
            e = json.loads(msg.data)
        except ValueError:
            return
        kind, name, t = e.get('type'), e.get('dart', '?'), e.get('t', 0.0)
        x, y = e.get('p', [0, 0, 0])[:2]
        aim = e.get('aim_err')
        aim_s = f', {aim:.1f} m from the aim point' if aim is not None else ''
        row = None
        if kind == 'fired':
            self.tally['fired'] += 1
            self.outcome[name] = False
            line = f'{C}fired{X}  {name}'
        elif kind in ('hit', 'water', 'taut') and self.outcome.get(name) is False:
            self.outcome[name] = True
            if kind == 'hit':
                self.tally['hit'] += 1
                reg = e.get('region', '?')
                self.regions[reg] = self.regions.get(reg, 0) + 1
                line = f'{G}{B}HIT{X}    {name} whale {e.get("whale")} ({reg}){aim_s}'
                row = ['hit', e.get('whale'), reg, 0.0]
            elif kind == 'water':
                self.tally['water'] += 1
                miss = e.get('miss')
                near = f'{miss:.1f} m from whale {e.get("nearest_whale")}' if miss is not None \
                    else 'no whale nearby'
                line = f'{Y}miss{X}   {name} in the water, {near}{aim_s}'
                row = ['miss', e.get('nearest_whale'), '', miss]
            else:
                self.tally['short'] += 1
                line = f'{Y}short{X}  {name} stopped by the tether (12 m) before landing'
                row = ['short', '', '', '']
            if aim is not None:
                self.aim_errs.append(aim)
        elif kind == 'stowed':
            line = f'{DIM}stowed {name} (reeled in){X}'
        else:
            return
        self.events.append(f'{DIM}{t:8.1f}s{X} {line}')
        if row is not None:
            self.csv.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), t, name, row[0],
                               round(x, 2), round(y, 2), row[1], row[2],
                               '' if row[3] in ('', None) else round(row[3], 2),
                               '' if aim is None else round(aim, 2), e.get('whale_depth', '')])
            self.log_file.flush()

    # --- output ---
    def cpu(self):
        if psutil is None:
            return ''
        if self.proc is None or not self.proc.is_running():
            self.proc = None
            for p in psutil.process_iter(['name', 'cmdline']):
                cl = ' '.join(p.info['cmdline'] or [])
                if 'gz sim' in cl and ' -s' in cl or (p.info['name'] or '').startswith('gz-sim-server'):
                    self.proc = p
                    p.cpu_percent()
                    break
        n = psutil.cpu_count() or 1
        gz = ''
        if self.proc is not None:  # process CPU is per thread (100% = one thread busy), as in top
            c = self.proc.cpu_percent() / 100.0
            gz = f'  Gazebo {c:.1f} of {n} threads ({100 * c / n:.0f}% of the machine)'
        mem = psutil.virtual_memory()
        return (f'CPU {psutil.cpu_percent():.0f}% of {n} threads{gz}  '
                f'RAM {mem.used / 2**30:.1f}/{mem.total / 2**30:.1f} GB')

    @staticmethod
    def fps(v, want=20.0):
        col = G if v >= want else Y if v >= want / 2 else R
        return f'{col}{v:4.1f}{X}'

    def stages(self, now):
        """[(label, done, detail)] of the loading sequence, in order."""
        st = self.status if self.status is not None and self.rates['px4'].hz() > 0.2 else None
        gz = self.stats is not None and now - self.stats[3] < 3
        out = [('Gazebo', gz, ''), ('PX4', st is not None, ''),
               ('preflight checks (EKF, sensors)', bool(st and st.pre_flight_checks_pass), '')]
        if 'whales' in self.expect:
            out.append(('whales in Gazebo', os.path.exists(self.whales_file), ''))
        if 'ripples' in self.expect:
            out.append(('moving water', os.path.exists(self.ripples_file), ''))
        if 'climb' in self.expect:
            alt = -self.lpos.z if self.lpos is not None else 0.0
            climbing = bool(st and st.nav_state == 17)
            detail = f'{alt:.0f} / {self.start_alt:.0f} m' if climbing else ''
            out.append((f'take off and climb to {self.start_alt:.0f} m',
                        os.path.exists(self.ready_file), detail))
        if 'video' in self.expect:
            v = self.video
            out.append(('video to the Herelink', bool(v and now - v[3] < 3 and v[0] > 5), ''))
        return out

    def banner(self, now):
        stages = self.stages(now)
        done = 0
        for _, ok, _ in stages:
            if not ok:
                break
            done += 1
        n = len(stages)
        if done == n:
            if self.t_ready is None:
                self.t_ready = now
                sys.stdout.write('\a')  # terminal bell: ready
            return [f'{G}{B} READY TO FLY {X}  {DIM}(loaded in '
                    f'{self.t_ready - self.t_start:.0f} s){X}']
        self.t_ready = None
        label, _, detail = stages[done]
        width = 30
        fill = int(width * done / n)
        spin = '|/-\\'[int(now * 4) % 4]
        bar = f'{G}{"#" * fill}{X}{DIM}{"." * (width - fill)}{X}'
        lines = [f'{Y}{B} LOADING {spin}{X} [{bar}] {done}/{n}  {label}'
                 + (f' ({detail})' if detail else '') + f'...  {DIM}{now - self.t_start:.0f} s{X}']
        lines.append('   ' + '  '.join(f'{G}+{X} {l}' if ok else f'{DIM}- {l}{X}'
                                       for l, ok, _ in stages))
        if 'climb' in self.expect:
            lines.append(f'   {DIM}the Herelink stays blank until READY (sticks are locked during the climb; '
                         f'leave the mode switch alone){X}')
        return lines

    def draw(self):
        cols = shutil.get_terminal_size((100, 40)).columns
        out = []

        def head(title):
            out.append(f'{B}{C}── {title} {"─" * max(0, min(cols, 100) - len(title) - 4)}{X}')

        now = time.monotonic()
        # simulation
        if self.stats and now - self.stats[3] < 3:
            st, rtf, paused, _ = self.stats
            rcol = G if rtf > 0.9 else Y if rtf > 0.6 else R
            sim = (f'sim time {B}{int(st // 3600):02d}:{int(st % 3600 // 60):02d}:'
                   f'{st % 60:04.1f}{X}  real-time {rcol}{rtf:.2f}x{X}'
                   + (f'  {R}{B}PAUSED{X}' if paused else ''))
        else:
            sim = f'{R}Gazebo not running{X}'
        out.append(f'{B} REMORA SIM STATUS{X}   {time.strftime("%H:%M:%S")}   {sim}')
        out.extend(self.banner(now))
        head('Simulation')
        out.append(f'  {self.cpu()}')
        r = self.rates
        v = self.video if self.video is not None and now - self.video[3] < 3 else None
        hl = (f'{self.fps(v[0])} ({v[1] / 1000:.1f} Mbit/s'
              + ('' if v[2] else f', {Y}held{X}') + ')') if v else f'{DIM}  - {X}'
        out.append(f'  Video fps   Gazebo camera {self.fps(r["gzcam"].hz())}   to Herelink {hl}'
                   f'   HUD {self.fps(r["hud"].hz(), 5)} Hz')

        head('Vehicle')
        s = self.status
        if s is not None and r['px4'].hz() > 0.2:
            armed = f'{R}{B}ARMED{X}' if s.arming_state == 2 else f'{DIM}disarmed{X}'
            mode = NAV.get(s.nav_state, str(s.nav_state))
            mcol = R if s.nav_state in (13, 5, 18, 12) or s.failsafe else G
            fs = f'  {R}{B}FAILSAFE{X}' if s.failsafe else ''
            bat = ''
            if self.battery is not None and self.battery.connected:
                pct = self.battery.remaining * 100
                bcol = G if pct > 40 else Y if pct > 20 else R
                bat = f'   battery {bcol}{pct:.0f}%{X} {self.battery.voltage_v:.1f} V'
            out.append(f'  Mode        {mcol}{B}{mode}{X}  {armed}{fs}{bat}')
        else:
            out.append(f'  {R}no PX4 data (XRCE agent?){X}')
        lp = self.lpos
        if lp is not None:
            spd = math.hypot(lp.vx, lp.vy)
            radar = f'  radar {self.radar:.1f} m' if self.radar is not None else ''
            out.append(f'  Altitude    {-lp.z:5.1f} m{radar}   speed {spd:4.1f} m/s '
                       f'(climb {-lp.vz:+.1f})   heading {math.degrees(lp.heading) % 360:3.0f} deg')
        g = self.gps
        if g is not None:
            out.append(f'  GPS         {g.latitude_deg:.5f}, {g.longitude_deg:.5f}   '
                       f'{FIX.get(g.fix_type, g.fix_type)}, {g.satellites_used} sats')

        head('Controller')
        sb = r['sbus'].hz()
        sticks = f'{G}sticks {sb:.0f} Hz{X}' if sb > 5 else f'{R}no sticks{X}'
        rel = os.path.exists(self.ready_file)
        link = f'{G}telemetry + video released{X}' if rel else f'{Y}telemetry + video held{X}'
        out.append(f'  Herelink    {sticks}   {link}')
        if self.rc is not None and now - self.rc[1] < 2:
            ch = self.rc[0]

            def on(c):
                return len(ch) >= c and ch[c - 1] > self.threshold
            safety = (f'{G}safety ON{X}' if on(self.safety_ch)
                      else f'{R}{B}SAFETY OFF (red reticle){X}')
            trig = f'{R}{B}TRIGGER{X}' if on(self.trigger_ch) else f'{DIM}trigger{X}'
            spool = f'{Y}{B}SPOOLING{X}' if on(self.spool_ch) else f'{DIM}spool{X}'
            out.append(f'  Payload     {safety}   {trig}   {spool}')
        else:
            out.append(f'  Payload     {DIM}no RC from MAVROS (remora not running?){X}')
        if self.gimbal is not None:
            out.append(f'  Gimbal      pitch {self.gimbal.y:+.0f} deg   yaw {self.gimbal.z:+.0f} deg')

        head('Whales')
        if self.whales:
            near = ''
            if lp is not None:
                d = min(math.hypot(w.position.x - lp.y, w.position.y - lp.x) for w in self.whales)
                near = f'   nearest {d:.0f} m away (horizontal)'
            out.append(f'  {len(self.whales)} whales{near}')
        else:
            out.append(f'  {DIM}no whales{X}')

        head('Darts')
        t = self.tally
        resolved = t['hit'] + t['water'] + t['short']
        rate = f'{100 * t["hit"] / resolved:.0f}%' if resolved else '-'
        reg = ', '.join(f'{k} {v}' for k, v in self.regions.items() if v)
        aim = ''
        if self.aim_errs:
            aim = f'   aim error mean {sum(self.aim_errs) / len(self.aim_errs):.1f} m'
        out.append(f'  fired {B}{t["fired"]}{X}   {G}hits {t["hit"]}{X}'
                   + (f' ({reg})' if reg else '')
                   + f'   {Y}misses {t["water"]}{X}   short {t["short"]}   hit rate {B}{rate}{X}{aim}')
        for line in self.events:
            out.append('  ' + line)
        out.append(f'  {DIM}log: {self.log_path}{X}')

        if self.msgs:
            head('PX4 messages')
            for ts, sev, text in self.msgs:
                col = R if sev == 'ERR' else Y if sev == 'WARN' else DIM
                out.append(f'  {DIM}{ts}{X} {col}{text[:cols - 14]}{X}')

        sys.stdout.write('\033[H' + '\n'.join(o + '\033[K' for o in out) + '\n\033[J')
        sys.stdout.flush()

    def destroy_node(self):
        sys.stdout.write('\033[?25h\n')
        self.log_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SimStatus()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
