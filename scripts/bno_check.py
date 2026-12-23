#!/usr/bin/env python3
"""
BNO085 against the RealSense gyro: how many degrees each says the rover turned. Only listens.

    python3 scripts/bno_check.py                 # 5 min parked: the drift of each, deg/min
    python3 scripts/bno_check.py --secs 60 --true 360     # while someone turns it 360 deg left

Keep the rover still for the first 5 s (gravity gives "up" for the RealSense gyro and its bias).
Works for any mounting of either sensor: both are measured about the vertical. Left = positive.
"""
import argparse
import math
import sys
import time

import numpy as np


def twist_z(q0, q):
    """Turn about the world's vertical from q0 to q (x, y, z, w), rad, -pi..pi."""
    x0, y0, z0, w0 = q0
    x, y, z, w = q
    dz = -w * z0 + z * w0 - x * y0 + y * x0          # z and w of q * conj(q0)
    dw = w * w0 + x * x0 + y * y0 + z * z0
    return 2 * math.atan2(dz, dw) if dw >= 0 else 2 * math.atan2(-dz, -dw)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--secs', type=float, default=300.0)
    ap.add_argument('--true', type=float, default=None, help='the real turn, deg, left positive')
    ap.add_argument('--bno', default='/bno/imu')
    ap.add_argument('--camera', default='/camera/camera/imu', help='needs accelerometer and gyro in one message')
    a = ap.parse_args()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    rclpy.init()
    n = rclpy.create_node('bno_check')
    B = {'q': None, 'yaw': 0.0, 'n': 0, 'jump': 0}
    C = {'still': [], 'up': None, 'bias': None, 'yaw': 0.0, 'raw': 0.0, 't': None, 'n': 0}
    t0 = time.monotonic()

    def bno(m):
        o = m.orientation
        q = (o.x, o.y, o.z, o.w)
        if B['q'] is not None and C['up'] is not None:
            d = twist_z(B['q'], q)
            if abs(d) > math.radians(20):            # 100 Hz: that is a chip reset, not a turn
                B['jump'] += 1
            else:
                B['yaw'] += d
            B['n'] += 1
        B['q'] = q

    def cam(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        w = np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
        f = np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
        if C['up'] is None:
            C['still'].append(np.r_[w, f])
            if time.monotonic() - t0 > 5.0 and len(C['still']) > 100:
                s = np.array(C['still'])
                g = s[:, 3:].mean(0)
                if not 8.5 < np.linalg.norm(g) < 11:
                    sys.exit(f'{a.camera}: no gravity in the accelerometer ({np.linalg.norm(g):.1f} m/s2)')
                if s[:, :3].std(0).max() > 0.03:
                    sys.exit('the rover moved in the first 5 s: start again with it parked')
                C['up'], C['bias'] = g / np.linalg.norm(g), s[:, :3].mean(0)
        elif C['t'] is not None and 0 < t - C['t'] < 0.1:
            C['raw'] += float(w @ C['up']) * (t - C['t'])
            C['yaw'] += float((w - C['bias']) @ C['up']) * (t - C['t'])
            C['n'] += 1
        C['t'] = t

    n.create_subscription(Imu, a.bno, bno, qos_profile_sensor_data)
    n.create_subscription(Imu, a.camera, cam, qos_profile_sensor_data)
    print(f'keep the rover still for 5 s, then measuring for {a.secs:.0f} s', flush=True)
    while time.monotonic() - t0 < a.secs + 5.0:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.monotonic() - t0 > 10 and (not B['n'] or not C['n']):
            sys.exit(f'no data from {a.bno if not B["n"] else a.camera}: is it running?')
    mins = a.secs / 60
    print(f'{"":26s}{"turned":>10s}{"deg/min":>10s}' + (f'{"error":>10s}' if a.true is not None else ''))
    for name, y in (('BNO085', B['yaw']), ('RealSense, bias removed', C['yaw']), ('RealSense, raw', C['raw'])):
        y = math.degrees(y)
        print(f'{name:26s}{y:+10.2f}{y / mins:+10.2f}' + (f'{y - a.true:+10.2f}' if a.true is not None else ''))
    print(f'{B["n"] / a.secs:.0f} Hz BNO, {C["n"] / a.secs:.0f} Hz RealSense, {B["jump"]} BNO heading jumps')


if __name__ == '__main__':
    main()
