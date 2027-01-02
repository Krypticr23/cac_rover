#!/usr/bin/env python3
"""
Is the motor bridge working? One command, no rover, about 40 s: PASS / FAIL per check.

    python3 scripts/bridge_check.py

Starts launch/bridge_test.launch.py (the rover's own protocol and settings) against the
SIMULATED board and drives it over /cmd_vel: link, forward, stop on silence, left turn,
e-stop, then a second start where the encoder lines stop half way. It never opens
/dev/rover_mcu, so nothing real can move; it uses its own ROS domain, so a running rover
stack does not hear it. Run it after every build, before plugging the board in.

It cannot tell wiring or direction faults on the rover: that is TESTING.md stage 2.
Exit code 0 when everything passes.
"""

import argparse
import math
import os
import re
import signal
import subprocess
import sys
import time


def counts(status):
    """The raw ENC counts in a /rover/status line, or None."""
    m = re.search(r'FL (-?\d+) FR (-?\d+) RL (-?\d+) RR (-?\d+)', status)
    return tuple(int(v) for v in m.groups()) if m else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--domain', type=int, default=97, help='ROS domain for the test (default 97)')
    ap.add_argument('--package', default='cac_rover', help='package whose bridge_test.launch.py to run')
    a = ap.parse_args()
    os.environ['ROS_DOMAIN_ID'] = str(a.domain)

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool, String

    rclpy.init()
    n = rclpy.create_node('bridge_check')
    got = {'odom': None, 'status': ''}
    n.create_subscription(Odometry, '/odom', lambda m: got.__setitem__('odom', m), 10)
    n.create_subscription(String, '/rover/status', lambda m: got.__setitem__('status', m.data), 10)
    cmd = n.create_publisher(Twist, '/cmd_vel', 10)
    estop = n.create_publisher(Bool, '/estop', 10)
    fails = []

    def check(name, ok, text):
        print(f'{"PASS" if ok else "FAIL"}  {name:16} {text}', flush=True)
        if not ok:
            fails.append(name)

    def run(secs, v=None, w=0.0, until=None):
        """Spin for secs, sending (v, w) at 10 Hz unless v is None. True if until() came true."""
        end, nxt = time.monotonic() + secs, 0.0
        while time.monotonic() < end:
            if v is not None and time.monotonic() >= nxt:
                nxt = time.monotonic() + 0.1
                t = Twist()
                t.linear.x, t.angular.z = float(v), float(w)
                cmd.publish(t)
            rclpy.spin_once(n, timeout_sec=0.02)
            if until and until():
                return True
        return False

    def pose():
        p = got['odom'].pose.pose
        return p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w)

    def speed():
        t = got['odom'].twist.twist
        return t.linear.x, t.angular.z

    def start(*args):
        got.update(odom=None, status='')
        # its own process group, so that stop() reaches the launch and everything it started
        return subprocess.Popen(['ros2', 'launch', a.package, 'bridge_test.launch.py', *args],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)

    def stop(p):
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
            if p.poll() is not None:
                return
            os.killpg(p.pid, sig)
            try:
                p.wait(timeout=8)
            except subprocess.TimeoutExpired:
                pass

    def link_up():
        s = got['status']
        return got['odom'] is not None and 'ENC live' in s and 'no HELLO_ACK' not in s

    def stopped():
        return max(map(abs, speed())) < 0.005

    p = start()
    try:
        up = run(15, until=link_up)
        check('link', up, got['status'] or 'no /rover/status')
        if up:
            run(1.5)
            c0, p0 = counts(got['status']), pose()
            run(4, v=0.12)
            v = speed()[0]
            ok = run(3, until=stopped)
            check('forward', abs(v - 0.12) < 0.012, f'asked 0.120 m/s, encoders say {v:.3f}')
            check('stop on silence', ok, 'wheels stop after /cmd_vel goes quiet')
            run(1.5)
            c1, p1 = counts(got['status']), pose()
            d = [y - x for x, y in zip(c0, c1)]
            check('counts', min(d[1:]) > 0 and d[0] == 0 and p1[0] - p0[0] > 0.3,
                  f'FL {d[0]} (simulated dead) FR {d[1]} RL {d[2]} RR {d[3]}, drove {p1[0] - p0[0]:.2f} m')
            run(3, v=0.0, w=0.25)
            vx, w = speed()
            check('left turn', abs(w - 0.25) < 0.03 and abs(vx) < 0.01,
                  f'asked +0.25 rad/s, encoders say {w:+.3f}, forward {vx:+.3f} m/s')
            run(3, until=stopped)
            run(2, v=0.12)
            moving = speed()[0] > 0.08
            estop.publish(Bool(data=True))
            quick = run(1.0, v=0.12, until=stopped)
            run(1.5, v=0.12)
            check('e-stop', moving and quick and stopped(), 'stops within 1 s and ignores /cmd_vel')
            estop.publish(Bool(data=False))
            run(2, v=0.12)
            check('e-stop release', speed()[0] > 0.08, 'drives again after false')
            run(1, v=0.0)
    finally:
        stop(p)

    p = start('fake_enc_stop:=10')
    try:
        if run(15, until=link_up):
            lost = run(15, v=0.12, until=lambda: 'STALE' in got['status'])
            x0 = pose()[0]
            run(2, v=0.12)
            check('encoder loss', lost and pose()[0] - x0 > 0.15,
                  'ENC lines stop: reported STALE, /odom carries on from the commands')
        else:
            check('encoder loss', False, 'second start: no link')
    finally:
        stop(p)
    n.destroy_node()
    rclpy.shutdown()
    print('BRIDGE OK' if not fails else f'BRIDGE NOT OK: {", ".join(fails)}')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
