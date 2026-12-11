"""Network side of the simulated SIYI A8 mini: the SIYI SDK (UDP) and the RTSP H.265 video stream.

Used by siyi_sim. Lets software written for the real camera (e.g. remora's gimbal_node /
camera_node, which use the SIYI SDK on UDP 37260 and rtsp://<camera>:8554/main.264) run unchanged
against the simulation, with the camera address pointed at this machine.

SDK frame: 55 66 | ctrl | data_len (LE u16) | seq (LE u16) | cmd_id | data | CRC16-CCITT/XModem (LE).
Implemented commands: 0x00 heartbeat, 0x01 firmware, 0x02 hardware ID (A8 mini), 0x05 manual zoom,
0x07 gimbal speed, 0x08 centre, 0x0A gimbal info, 0x0D attitude, 0x0E set angles, 0x0F absolute
zoom, 0x18 current zoom, 0x25 data stream (attitude pushed at the requested rate). Angles use the
SIYI convention: degrees x10, pitch negative = down, yaw positive = left (relative to the vehicle).
"""
import shutil
import socket
import struct
import subprocess
import threading
import time

import numpy as np


def crc16_xmodem(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


class SiyiSdkServer:
    """SIYI SDK over UDP. gimbal: object with attitude() -> (yaw, pitch, roll, yaw_rate, pitch_rate,
    roll_rate) [deg, deg/s, SIYI convention], speed(yaw, pitch) [-100..100], set_angles(yaw, pitch)
    [deg, SIYI convention] and center()."""

    FW = bytes.fromhex('00000000') + bytes.fromhex('6e030203') + bytes.fromhex('00000000')  # cam, gimbal, zoom
    HW_ID = b'73' + b'0' * 8  # 'A8 mini': first two chars, reversed by the SDK -> '73'
    STREAM_HZ = {1: 2, 2: 4, 3: 5, 4: 10, 5: 20, 6: 50, 7: 100}

    def __init__(self, gimbal, port=37260, logger=None):
        self.gimbal = gimbal
        self.log = logger
        self.seq = 0
        self.lock = threading.Lock()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('0.0.0.0', port))
        self.stream_to = {}  # addr -> period [s]
        self.clients = set()
        threading.Thread(target=self._rx_loop, daemon=True).start()
        threading.Thread(target=self._stream_loop, daemon=True).start()

    def _frame(self, cmd, data=b''):
        with self.lock:
            self.seq = (self.seq + 1) & 0xFFFF
            seq = self.seq
        body = b'\x55\x66\x02' + struct.pack('<HH', len(data), seq) + bytes([cmd]) + data
        return body + struct.pack('<H', crc16_xmodem(body))

    def _attitude_data(self):
        y, p, r, yr, pr, rr = self.gimbal.attitude()
        v = [int(round(10 * x)) for x in (y, p, r, yr, pr, rr)]
        return struct.pack('<6h', *[max(-32768, min(32767, x)) for x in v])

    def _send(self, addr, cmd, data=b''):
        try:
            self.sock.sendto(self._frame(cmd, data), addr)
        except OSError:
            pass

    def _rx_loop(self):
        while True:
            try:
                buf, addr = self.sock.recvfrom(1024)
            except OSError:
                continue
            i = 0
            while i + 10 <= len(buf):
                if buf[i] != 0x55 or buf[i + 1] != 0x66:
                    i += 1
                    continue
                n = struct.unpack_from('<H', buf, i + 3)[0]
                end = i + 10 + n
                if end > len(buf):
                    break
                pkt = buf[i:end]
                i = end
                if struct.unpack_from('<H', pkt, len(pkt) - 2)[0] != crc16_xmodem(pkt[:-2]):
                    continue
                if addr not in self.clients:
                    self.clients.add(addr)
                    if self.log:
                        self.log.info(f'SIYI SDK client {addr[0]}:{addr[1]}')
                self._handle(addr, pkt[7], pkt[8:-2])

    def _handle(self, addr, cmd, data):
        g = self.gimbal
        if cmd == 0x00:
            return
        if cmd == 0x01:
            self._send(addr, cmd, self.FW)
        elif cmd == 0x02:
            self._send(addr, cmd, self.HW_ID)
        elif cmd == 0x0A:
            # reserved x3, record state, motion mode (1 = follow), mounting direction (1 = normal)
            self._send(addr, cmd, bytes([0, 0, 0, 0, 1, 1, 0, 0, 0, 0]))
        elif cmd == 0x0D:
            self._send(addr, cmd, self._attitude_data())
        elif cmd == 0x07 and len(data) >= 2:
            yaw, pitch = struct.unpack('<bb', data[:2])
            g.speed(yaw, pitch)
            self._send(addr, cmd, b'\x01')
        elif cmd == 0x08:
            g.center()
            self._send(addr, cmd, b'\x01')
        elif cmd == 0x0E and len(data) >= 4:
            yaw, pitch = struct.unpack('<hh', data[:4])
            g.set_angles(yaw / 10.0, pitch / 10.0)
            self._send(addr, cmd, self._attitude_data()[:6])
        elif cmd in (0x05, 0x0F, 0x18):
            self._send(addr, cmd, b'\x01\x00' if cmd != 0x05 else struct.pack('<H', 10))  # zoom 1.0x
        elif cmd == 0x25 and len(data) >= 2:
            if data[0] == 1:  # attitude
                hz = self.STREAM_HZ.get(data[1], 0)
                if hz:
                    self.stream_to[addr] = 1.0 / hz
                else:
                    self.stream_to.pop(addr, None)
            self._send(addr, cmd, data[:1])

    def _stream_loop(self):
        due = {}
        while True:
            now = time.monotonic()
            for addr, period in list(self.stream_to.items()):
                if now >= due.get(addr, 0.0):
                    self._send(addr, 0x0D, self._attitude_data())
                    due[addr] = now + period
            time.sleep(0.005)


def nvenc_available(width=1280, height=720):
    """True if ffmpeg's hevc_nvenc works here (needs ffmpeg + an NVIDIA driver with NVENC; in WSL2
    the driver's libnvidia-encode comes from Windows). GStreamer 1.20's nvh265enc can't be used:
    it only knows NVENC's legacy presets, which current drivers have removed."""
    if not shutil.which('ffmpeg'):
        return False
    try:
        r = subprocess.run(
            ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'lavfi', '-i',
             f'color=c=black:s={width}x{height}:r=25', '-frames:v', '3',
             '-c:v', 'hevc_nvenc', '-preset', 'p1', '-f', 'null', '-'],
            capture_output=True, timeout=20)
        return r.returncode == 0
    except Exception:
        return False


class RtspH265Server:
    """rtsp://<host>:<port><path>: H.265 of the frames given to push(), encoded by
    encoder='nvenc' (NVIDIA GPU, via an ffmpeg process), 'x265' (CPU) or 'auto' (nvenc if it works).
    The encoder only runs while a client is connected."""

    def __init__(self, width, height, fps, port=8554, path='/main.264', bitrate_kbps=4000,
                 encoder='auto', logger=None):
        import gi
        gi.require_version('Gst', '1.0')
        gi.require_version('GstRtspServer', '1.0')
        from gi.repository import Gst, GstRtspServer, GLib
        Gst.init(None)
        self.Gst = Gst
        self.log = logger
        self.w, self.h, self.fps, self.kbps = width, height, fps, bitrate_kbps
        if encoder == 'auto':
            encoder = 'nvenc' if nvenc_available(width, height) else 'x265'
        self.encoder = encoder
        self.srcs = []
        self.ffmpeg = None
        self.frame = None  # latest frame for the ffmpeg writer thread
        self.frame_ready = threading.Condition()
        self.lock = threading.Lock()
        self.server = GstRtspServer.RTSPServer()
        self.server.set_service(str(port))
        factory = GstRtspServer.RTSPMediaFactory()
        if encoder == 'nvenc':
            # ffmpeg (hevc_nvenc) writes an H.265 byte stream; h265parse splits it into frames
            launch = ('( appsrc name=src is-live=true format=time do-timestamp=true '
                      'caps=video/x-h265,stream-format=byte-stream '
                      '! h265parse config-interval=-1 ! rtph265pay name=pay0 pt=96 config-interval=1 )')
            threading.Thread(target=self._ffmpeg_writer, daemon=True).start()
        else:
            launch = (
                f'( appsrc name=src is-live=true format=time do-timestamp=true max-buffers=2 leaky-type=2 '
                f'caps=video/x-raw,format=RGB,width={width},height={height},framerate={fps}/1 '
                f'! queue leaky=downstream max-size-buffers=2 ! videoconvert ! video/x-raw,format=I420 '
                f'! x265enc tune=zerolatency speed-preset=ultrafast bitrate={bitrate_kbps} key-int-max={fps} '
                f'! video/x-h265,profile=main ! rtph265pay name=pay0 pt=96 config-interval=1 )')
        factory.set_launch(launch)
        factory.set_shared(True)
        factory.connect('media-configure', self._on_media)
        self.server.get_mount_points().add_factory(path, factory)
        self.server.attach(None)
        self.loop = GLib.MainLoop()
        threading.Thread(target=self.loop.run, daemon=True).start()
        if self.log:
            self.log.info(f'RTSP H.265 encoder: {encoder}' + (' (NVIDIA NVENC via ffmpeg)' if encoder == 'nvenc' else ' (CPU)'))

    def _on_media(self, factory, media):
        src = media.get_element().get_child_by_name('src')
        with self.lock:
            self.srcs.append(src)
            if self.encoder == 'nvenc' and self.ffmpeg is None:
                self._start_ffmpeg()
        media.connect('unprepared', lambda m: self._drop(src))
        if self.log:
            self.log.info('RTSP client connected: streaming H.265')

    def _drop(self, src):
        with self.lock:
            if src in self.srcs:
                self.srcs.remove(src)
            if not self.srcs and self.ffmpeg is not None:
                self._stop_ffmpeg()

    # --- NVENC (ffmpeg process): RGB frames in on stdin, H.265 byte stream out on stdout ---
    def _start_ffmpeg(self):
        self.ffmpeg = subprocess.Popen(
            ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
             '-s', f'{self.w}x{self.h}', '-r', str(self.fps), '-i', '-',
             '-c:v', 'hevc_nvenc', '-preset', 'p1', '-tune', 'ull', '-zerolatency', '1', '-delay', '0',
             '-rc', 'cbr', '-b:v', f'{self.kbps}k', '-g', str(self.fps), '-bf', '0',
             '-flush_packets', '1', '-f', 'hevc', '-'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        threading.Thread(target=self._ffmpeg_reader, args=(self.ffmpeg,), daemon=True).start()

    def _stop_ffmpeg(self):
        proc, self.ffmpeg = self.ffmpeg, None
        try:
            proc.stdin.close()
            proc.wait(timeout=2)
        except Exception:
            proc.kill()

    def _ffmpeg_reader(self, proc):
        while True:
            data = proc.stdout.read1(1 << 16) if hasattr(proc.stdout, 'read1') else proc.stdout.read(1 << 16)
            if not data:
                break
            with self.lock:
                srcs = list(self.srcs)
            for src in srcs:
                src.emit('push-buffer', self.Gst.Buffer.new_wrapped(data))
        if proc.poll() not in (None, 0) and self.log:
            self.log.error(f'ffmpeg (hevc_nvenc) exited with {proc.returncode}')

    def _ffmpeg_writer(self):
        # Separate thread so a slow encoder drops frames instead of blocking the camera callback
        while True:
            with self.frame_ready:
                while self.frame is None:
                    self.frame_ready.wait()
                frame, self.frame = self.frame, None
            proc = self.ffmpeg
            if proc is None:
                continue
            try:
                proc.stdin.write(frame)
            except Exception:
                pass

    @property
    def active(self):
        return bool(self.srcs)

    def push(self, rgb: bytes):
        if self.encoder == 'nvenc':
            with self.frame_ready:
                self.frame = rgb
                self.frame_ready.notify()
            return
        with self.lock:
            srcs = list(self.srcs)
        for src in srcs:
            src.emit('push-buffer', self.Gst.Buffer.new_wrapped(rgb))
