"""Herelink -> WSL bridge (runs on Windows, Python standard library only).

The Herelink controller, set to dual control as the *secondary* with this PC as its main, sends its
RC over Wi-Fi: UDP packets to port 16666 of the main, 27 bytes each, byte 0 the type (32 = SBUS1,
the flight controller's 16 channels; 33 = SBUS2, the gimbal output), byte 1 a frame counter,
bytes 3.. an SBUS channel block (16 x 11 bits). To be offered as a main, the PC advertises itself
the way CubePilot's HerelinkWindowsJoystick does: an mDNS _mavlink._udp service
"HereLink-<PC name>".

WSL (NAT networking) can't receive from the LAN or take part in mDNS, so this runs on Windows:
it advertises the service and forwards every packet unchanged to WSL (px4_mpc herelink_rc),
plus, once a second, "HLIP <Herelink IP>" so herelink_rc can open telemetry and video to it.
launch_mpc_demo.sh --herelink starts it; stop_mpc_demo.sh stops it.

Usage: py -3 herelink_bridge.py WSL_IP [WSL_PORT=16666] [LOG_FILE]
"""
import socket
import struct
import sys
import threading
import time

WSL = (sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 16666)
LOG = open(sys.argv[3], 'a', buffering=1) if len(sys.argv) > 3 else sys.stdout
RC_PORT = 16666
MAV_PORT = 14551  # advertised MAVLink port (Windows QGC holds 14550)
MDNS = ('224.0.0.251', 5353)
HOST = socket.gethostname().split('.')[0]
SERVICE = '_mavlink._udp.local'
INSTANCE = f'HereLink-{HOST}.{SERVICE}'
TARGET = f'{HOST}.local'


def log(text):
    LOG.write(time.strftime('%H:%M:%S ') + text + '\n')


def lan_ip():
    """The address of the interface with the default route (no packet is sent)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('8.8.8.8', 53))
        return s.getsockname()[0]
    finally:
        s.close()


def name(n):
    return b''.join(bytes([len(p)]) + p.encode() for p in n.split('.')) + b'\0'


def rr(n, typ, data, ttl, flush):
    return name(n) + struct.pack('>HHIH', typ, 0x8001 if flush else 1, ttl, len(data)) + data


def mdns_answer(ip):
    return (struct.pack('>HHHHHH', 0, 0x8400, 0, 4, 0, 0)
            + rr(SERVICE, 12, name(INSTANCE), 4500, False)
            + rr(INSTANCE, 33, struct.pack('>HHH', 0, 0, MAV_PORT) + name(TARGET), 120, True)
            + rr(INSTANCE, 16, b'\0', 4500, True)
            + rr(TARGET, 1, socket.inet_aton(ip), 120, True))


def read_name(b, o):
    parts, jumped, end = [], False, o
    while b[o]:
        n = b[o]
        if n & 0xC0 == 0xC0:
            if not jumped:
                end = o + 2
            o, jumped = ((n & 0x3F) << 8) | b[o + 1], True
            continue
        parts.append(b[o + 1:o + 1 + n].decode(errors='replace'))
        o += 1 + n
    return '.'.join(parts), (end if jumped else o + 1)


def mdns(ip):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('', 5353))
    s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                 socket.inet_aton(MDNS[0]) + socket.inet_aton(ip))
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(ip))
    s.settimeout(1.0)
    pkt, last = mdns_answer(ip), 0.0
    wanted = (SERVICE.lower(), INSTANCE.lower(), TARGET.lower())
    while True:
        if time.time() - last > 5.0:  # unsolicited announcements
            s.sendto(pkt, MDNS)
            last = time.time()
        try:
            b, src = s.recvfrom(9000)
            if struct.unpack('>H', b[2:4])[0] & 0x8000:
                continue  # a response
            o, qs = 12, []
            for _ in range(struct.unpack('>H', b[4:6])[0]):
                q, o = read_name(b, o)
                qs.append(q.lower())
                o += 4
        except (socket.timeout, IndexError, struct.error):
            continue
        if any(q in wanted for q in qs):
            s.sendto(pkt, MDNS)


def main():
    ip = lan_ip()
    log(f'advertising {INSTANCE} at {ip}; forwarding UDP {RC_PORT} to {WSL[0]}:{WSL[1]}')
    threading.Thread(target=mdns, args=(ip,), daemon=True).start()
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(('', RC_PORT))
    rx.settimeout(1.0)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    streaming, n, last, told = False, 0, 0.0, 0.0
    while True:
        try:
            b, src = rx.recvfrom(4096)
        except socket.timeout:
            if streaming and time.time() - last > 1.0:
                log(f'stream stopped ({n} packets)')
                streaming = False
            continue
        if not streaming:
            log(f'stream from {src[0]}')
            streaming, n = True, 0
        n, last = n + 1, time.time()
        tx.sendto(b, WSL)
        if last - told > 1.0:
            tx.sendto(b'HLIP ' + src[0].encode(), WSL)
            told = last


if __name__ == '__main__':
    main()
