#!/usr/bin/env python3
"""Print every object in Vicon Tracker's UDP object stream (port 51001), in metres.

    ros2 run hopcopter_perception vicon_objects.py [--port 51001] [--seconds 3]

Run it while hardware.launch.py is NOT running (both would read the same port).
Averages each object's position over the listening time. The position is the Tracker object's
origin (by default the centre of its markers), in Vicon's world frame = the map's world frame.
Packet format: include/hopcopter_perception/vicon_udp.hpp.
"""
import argparse
import socket
import struct
import time

import numpy as np


def parse(buf):
    out = []
    if len(buf) < 5:
        return out
    frame, items = struct.unpack_from('<IB', buf, 0)
    off = 5
    for _ in range(items):
        if off + 3 > len(buf):
            break
        _id, size = struct.unpack_from('<BH', buf, off)
        off += 3
        if size >= 24 + 48 and off + size <= len(buf):
            name = buf[off:off + 24].split(b'\0')[0].decode(errors='replace')
            vals = struct.unpack_from('<6d', buf, off + 24)
            out.append((name, np.array(vals[:3]) / 1000.0, np.degrees(vals[3:])))
        off += size
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=51001)
    ap.add_argument('--seconds', type=float, default=3.0)
    a = ap.parse_args()
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('', a.port))
    s.settimeout(1.0)
    seen = {}
    t_end = time.time() + a.seconds
    while time.time() < t_end:
        try:
            buf = s.recv(4096)
        except socket.timeout:
            print('no packets yet (is Tracker streaming to this computer?)')
            continue
        for name, p, rot in parse(buf):
            if np.any(p) or np.any(rot):  # all zeros = Tracker has lost it
                seen.setdefault(name, []).append(np.r_[p, rot])
    if not seen:
        print('no tracked objects received')
    for name, rows in sorted(seen.items()):
        m = np.mean(rows, axis=0)
        sd = np.std(rows, axis=0)
        print(f'{name:24s} x {m[0]:+.3f}  y {m[1]:+.3f}  z {m[2]:+.3f} m'
              f'  (std {sd[:3].max() * 1000:.1f} mm, {len(rows)} samples)'
              f'   rot {m[3]:+.1f} {m[4]:+.1f} {m[5]:+.1f} deg')


if __name__ == '__main__':
    main()
