"""Read PX4 parameters over MAVLink (uXRCE-DDS does not bridge parameter reads).

Uses PX4's offboard MAVLink link: in SITL PX4 sends to udp 14540 (px4-rc.mavlink), so listening
there works with no PX4 changes. On a real vehicle, point `url` at the companion-computer link.
"""

import time


def read_px4_params(names, url='udpin:0.0.0.0:14540', timeout=60.0, logger=None):
    """Return {name: float} for the parameters PX4 answered within `timeout` seconds (wall).

    Missing names (no PX4, or no reply) are simply absent from the result; callers fall back to
    their own defaults. All parameters read here are floats (MAV_PARAM_TYPE_REAL32), so the
    MAVLink value needs no byte-wise decoding.
    """
    try:
        from pymavlink import mavutil
    except ImportError:
        if logger:
            logger.warning('pymavlink not installed: not reading PX4 parameters')
        return {}

    deadline = time.monotonic() + timeout
    values = {}
    conn = None
    try:
        conn = mavutil.mavlink_connection(url, source_system=1, source_component=191)
        if logger:
            logger.info(f'waiting for PX4 heartbeat on {url} (up to {timeout:.0f} s)')
        hb = None
        while hb is None and time.monotonic() < deadline:
            hb = conn.wait_heartbeat(timeout=1.0)
        if hb is None:
            if logger:
                logger.warning('no PX4 heartbeat: using default limits')
            return values

        pending = set(names)
        next_request = 0.0
        while pending and time.monotonic() < deadline:
            if time.monotonic() >= next_request:  # (re)request whatever is still missing
                for name in pending:
                    conn.mav.param_request_read_send(conn.target_system, conn.target_component,
                                                     name.encode(), -1)
                next_request = time.monotonic() + 1.0
            msg = conn.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.2)
            if msg is None:
                continue
            name = msg.param_id.rstrip('\x00') if isinstance(msg.param_id, str) \
                else msg.param_id.decode().rstrip('\x00')
            if name in pending:
                values[name] = float(msg.param_value)
                pending.discard(name)
        if pending and logger:
            logger.warning(f'PX4 did not return: {sorted(pending)}')
    except Exception as e:  # never let this stop the controller from starting
        if logger:
            logger.warning(f'reading PX4 parameters failed: {e}')
    finally:
        if conn is not None:
            conn.close()
    return values
