"""testbot_bridge.py against a fake motor board on 127.0.0.1 (no hardware)."""
import math
import os
import socket
import sys
import threading
import time

import pytest
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Imu, LaserScan
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import testbot_bridge as tb  # noqa: E402
from testbot_bridge import TestbotBridge as Bridge, parse_port  # noqa: E402


class FakeBoard:
    """TCP server: records the lines, sends RC at 10 Hz unless muted. Newest client wins."""

    def __init__(self):
        self.srv = socket.socket()
        self.srv.bind(('127.0.0.1', 0))
        self.srv.listen(5)
        self.srv.settimeout(0.02)
        self.port = self.srv.getsockname()[1]
        self.lines = []                  # (time, connection number, text)
        self.connections = 0
        self.mute, self.ch5 = False, 0
        self.conn = None
        self.alive = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        buf, last_rc = b'', 0.0
        while self.alive:
            try:
                new, _ = self.srv.accept()
                self.kick()
                new.settimeout(0.01)
                self.conn, buf = new, b''
                self.connections += 1
            except socket.timeout:
                pass
            if self.conn is None:
                continue
            try:
                if not self.mute and time.monotonic() - last_rc >= 0.1:
                    last_rc = time.monotonic()
                    self.conn.sendall(f'RC,{self.ch5},0,0\n'.encode())
                data = self.conn.recv(4096)
                if not data:
                    self.kick()
                    continue
                *done, buf = (buf + data).split(b'\n')
                for d in done:
                    self.lines.append((time.monotonic(), self.connections, d.decode()))
                    if d == b'HELLO,1':
                        self.conn.sendall(b'HELLO_ACK,1,ESP32_ROVER,1\n')
            except socket.timeout:
                pass
            except OSError:
                self.kick()

    def kick(self):
        if self.conn is not None:
            self.conn.close()
            self.conn = None

    def drives(self, since=0.0):
        out = []
        for t, _, s in list(self.lines):
            if t >= since and s.startswith('DRIVE,'):
                out.append((int(s.split(',')[2]), int(s.split(',')[3])))
        return out

    def close(self):
        self.alive = False
        self.thread.join(1.0)
        self.kick()
        self.srv.close()


def spin(node, seconds, cmd=None):
    """Spin, repeating cmd = (v, w) at 20 Hz like Nav2 does."""
    end, next_cmd = time.monotonic() + seconds, 0.0
    while time.monotonic() < end:
        if cmd is not None and time.monotonic() >= next_cmd:
            next_cmd = time.monotonic() + 0.05
            node.on_cmd(twist(*cmd))
        rclpy.spin_once(node, timeout_sec=0.005)


def twist(v, w):
    m = Twist()
    m.linear.x, m.angular.z = float(v), float(w)
    return m


def until(node, cond, timeout=5.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, 'timed out'
        rclpy.spin_once(node, timeout_sec=0.005)


def running(guard):
    board = FakeBoard()
    rclpy.init(args=['--ros-args', '-p', f'port:=tcp://127.0.0.1:{board.port}', '-p', f'guard:={guard}'],
               domain_id=41)
    node = Bridge()
    try:
        until(node, lambda: node.ready and node.hello)
        yield node, board
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        board.close()


@pytest.fixture
def bot():
    """No sensors here: the guard is off."""
    yield from running('false')


@pytest.fixture
def guarded():
    yield from running('true')


def test_parse_port():
    assert parse_port('tcp://192.168.1.28:8888') == ('192.168.1.28', 8888)
    assert parse_port('/dev/ttyUSB0') == '/dev/ttyUSB0'
    for bad in ('tcp://host', 'http://host:1', 'tcp://:8888'):
        with pytest.raises(ValueError):
            parse_port(bad)


def test_defaults_and_mapping(bot):
    node, _ = bot
    assert (node.rate, node.pwm_min, node.pulse_on, node.pulse_off) == (10.0, 175, 0.18, 0.3)
    assert not (node.publish_tf or node.invert_left or node.invert_right or node.swap_sides)
    assert node.plan(0.0, 0.0)[0] == (0, 0)
    pwm, _, duty, avg = node.plan(0.02, 0.02)
    assert pwm[0] == pwm[1] >= node.pwm_min and 0 < duty < 0.2
    assert avg == pytest.approx((0.02, 0.02))
    # the calibrated turn: PWM 205 with the calibrated pulses
    half = node.track / 2
    pwm, _, duty, _ = node.plan(-1.121 * half, 1.121 * half)
    assert pwm == (-205, 205) and duty == pytest.approx(0.375, abs=0.01)
    pwm, share, duty, avg = node.plan(0.02, 0.10)        # arc: both forward, left slower
    assert node.pwm_min <= pwm[0] < pwm[1] and share[0] < 1.0
    assert avg == pytest.approx((0.02, 0.10))
    assert node.plan(1.0, 1.0)[0] == (255, 255)


def test_zero_is_stop_and_lines_keep_coming(bot):
    node, board = bot
    t0 = time.monotonic()
    spin(node, 1.0, cmd=(0.0, 0.0))
    got = [(t, s) for t, _, s in board.lines if t >= t0]
    assert got and all(s.startswith('STOP,') for _, s in got)
    assert max(b[0] - a[0] for a, b in zip(got, got[1:])) < 0.3
    assert node.x == node.v == node.w == 0.0


def test_slow_forward_is_pulsed_and_odom_is_average(bot):
    node, board = bot
    t0 = time.monotonic()
    spin(node, 3.0, cmd=(0.03, 0.0))
    d = board.drives(t0)
    assert d and all(left == right >= node.pwm_min for left, right in d)
    stops = [s for t, _, s in board.lines if t >= t0 and s.startswith('STOP')]
    assert stops, 'no pause between pulses'
    assert node.v == pytest.approx(0.03, abs=0.002) and node.w == pytest.approx(0.0, abs=1e-6)
    assert 0.06 < node.x < 0.13          # about 0.09 m; full-on would be 0.45 m


def test_left_turn_signs(bot):
    node, board = bot
    t0 = time.monotonic()
    spin(node, 1.0, cmd=(0.0, 1.0))
    d = board.drives(t0)
    assert d and all(left < 0 < right for left, right in d)
    assert node.w > 0 and node.th > 0


def test_estop(bot):
    node, board = bot
    spin(node, 0.5, cmd=(0.05, 0.0))
    node.on_estop(Bool(data=True))
    spin(node, 0.1)
    t0, x = time.monotonic(), node.x
    spin(node, 0.8, cmd=(0.05, 0.0))
    assert not board.drives(t0)
    assert node.x == x and node.v == 0.0
    node.on_estop(Bool(data=False))
    spin(node, 0.5, cmd=(0.05, 0.0))
    assert board.drives(t0)


def test_cmd_timeout(bot):
    node, board = bot
    spin(node, 0.5, cmd=(0.05, 0.0))
    spin(node, 0.8)
    t0, x = time.monotonic(), node.x
    spin(node, 0.8)
    assert not board.drives(t0)
    assert node.x == x and node.v == 0.0


def test_rc_override(bot):
    node, board = bot
    board.ch5 = 2000
    until(node, lambda: node.manual)
    t0 = time.monotonic()
    spin(node, 0.6, cmd=(0.05, 0.0))
    assert not board.drives(t0)


@pytest.mark.parametrize('how', ['silent', 'closed'])
def test_lost_link_reconnects_without_resuming(bot, how):
    node, board = bot
    node.cmd_timeout = 30.0              # so only the link logic can stop the old command
    node.on_cmd(twist(0.05, 0.0))
    spin(node, 0.4)
    assert board.drives()
    first = board.connections
    t_lost = time.monotonic()
    if how == 'silent':
        board.mute = True
        until(node, lambda: not node.ready, timeout=2.0)
        assert 0.4 < time.monotonic() - t_lost < 1.2
    else:
        board.kick()
        until(node, lambda: not node.ready, timeout=2.0)
    node.on_cmd(twist(0.05, 0.0))        # sent while down: must be dropped
    x = node.x
    board.mute = False
    until(node, lambda: node.ready and board.connections > first)
    t0 = time.monotonic()
    spin(node, 1.0)
    assert not board.drives(t0)
    assert node.x == x and node.v == 0.0
    node.on_cmd(twist(0.05, 0.0))        # a new message moves it again
    spin(node, 0.4)
    assert board.drives(t0)


def test_no_board_does_not_block():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()                            # nothing listens there
    rclpy.init(args=['--ros-args', '-p', f'port:=tcp://127.0.0.1:{port}'], domain_id=41)
    node = Bridge()
    try:
        t0 = time.monotonic()
        spin(node, 0.6, cmd=(0.05, 0.0))
        assert time.monotonic() - t0 < 1.0
        assert not node.ready and node.x == node.v == 0.0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


# ---------------------------------------------------------------- guard
IMU, SCAN, FILT = '/imu/data', '/scan', '/odometry/filtered'
CAM = '/camera/camera_info'
ODOM_TF, MAP_TF, ARENA_TF = 'TF odom->base_footprint', 'TF map->odom', 'TF arena->map'
RATES = {IMU: 50, SCAN: 6, FILT: 30, ODOM_TF: 30, MAP_TF: 20}        # Hz, as measured on the fake stack


class Stack:
    """Calls the bridge's subscription callbacks as the sensors, the EKF and slam_toolbox do."""

    def __init__(self, node):
        self.node, self.dead, self.due = node, set(), {}
        self.rates = dict(RATES)
        self.scan_stamp = None
        self.points = []                 # (bearing deg, range m) in the scan

    def stamp(self, ago=0.0):
        t = self.node.get_clock().now().nanoseconds - int(ago * 1e9)
        return Time(sec=t // 10 ** 9, nanosec=t % 10 ** 9)

    def send(self, name):
        n = self.node
        if name == SCAN:
            n.on_scan(self.scan())
            self.scan_stamp = self.stamp(0.17 - 0.3)     # what slam_toolbox makes of it
        elif name == IMU:
            m = Imu()
            m.header.stamp = self.stamp()
            n.note(IMU, m.header)
        elif name == CAM:
            m = CameraInfo()
            m.header.stamp = self.stamp()
            n.note(CAM, m.header)
        elif name == FILT:
            m = Odometry()
            m.header.stamp = self.stamp()
            n.note(FILT, m.header)
        else:
            t = TransformStamped()
            parent, child = name[3:].split('->')
            t.header.frame_id, t.child_frame_id = parent, child
            t.header.stamp = self.stamp()
            if name == MAP_TF:           # the stamp of the last scan, repeated at 20 Hz
                if self.scan_stamp is None:
                    return
                t.header.stamp = self.scan_stamp
            n.on_tf(TFMessage(transforms=[t]))

    def scan(self):
        m = LaserScan()
        m.header.stamp = self.stamp(0.17)
        m.angle_min, m.angle_increment = -math.pi, math.radians(1.0)
        ranges = [math.inf] * 360
        for deg, r in self.points:
            ranges[int(round(deg)) + 180] = float(r)
        m.ranges = ranges
        return m

    def run(self, seconds, cmd=None, stop_when=None):
        end, next_cmd = time.monotonic() + seconds, 0.0
        while time.monotonic() < end:
            now = time.monotonic()
            for name, hz in self.rates.items():
                if name not in self.dead and now >= self.due.get(name, 0.0):
                    self.due[name] = now + 1.0 / hz
                    self.send(name)
            if cmd is not None and now >= next_cmd:
                next_cmd = now + 0.05
                self.node.on_cmd(twist(*cmd))
            rclpy.spin_once(self.node, timeout_sec=0.002)
            if stop_when is not None and stop_when():
                return time.monotonic()
        return None


def test_guard_ages():
    g = tb.Guard({'a': 0.5, 'b': 0.5}, optional=('b',))
    assert g.problems(0.0, 100.0) == ['a never seen']
    g.note('a', 100.0, 0.0)
    assert g.problems(0.4, 100.4) == []
    g.note('a', 100.0, 0.4)                              # the same stamp again is not news
    assert g.problems(0.6, 100.0) == ['a 0.6 s old']
    g.note('a', 101.0, 0.6)
    g.note('b', 101.2, 0.6)                              # stamped ahead, like the tag anchor
    assert g.problems(0.7, 101.0) == []
    assert len(g.problems(0.7, 109.0)) == 2              # arriving, but far behind
    g.note('a', 109.0, 1.2)
    assert g.problems(1.3, 109.0)[0].startswith('b ')    # once seen, it must keep coming


def test_guard_blocks_until_all_seen_and_does_not_false_stop(guarded):
    node, board = guarded
    s = Stack(node)
    s.dead = {MAP_TF}
    s.run(1.5, cmd=(0.05, 0.0))
    assert not board.drives() and 'TF map->odom never seen' in node.refusal()
    s.dead = set()
    assert s.run(3.0, stop_when=lambda: not node.refusal())
    # standing still, then driving: never refused
    bad = []
    s.run(4.0, stop_when=lambda: bad.append(node.refusal()) if node.refusal() else None)
    s.run(3.0, cmd=(0.05, 0.0), stop_when=lambda: bad.append(node.refusal()) if node.refusal() else None)
    assert not bad and board.drives()


@pytest.mark.parametrize('what, limit', [(IMU, 0.3), (SCAN, 0.8), (FILT, 0.5), (ODOM_TF, 0.5), (MAP_TF, 0.8),
                                         (ARENA_TF, 0.8)])
def test_guard_stops_and_resumes_after_a_short_outage(guarded, what, limit):
    node, board = guarded
    s = Stack(node)
    if what == ARENA_TF:
        s.rates[ARENA_TF] = 20
    s.run(1.6)
    s.run(1.0, cmd=(0.05, 0.0))
    assert board.drives() and not node.refusal()
    said = []
    node.status_pub.publish = lambda m: said.append(m.data)
    s.dead, t0 = {what}, time.monotonic()
    stopped = s.run(2.0, cmd=(0.05, 0.0), stop_when=node.refusal)
    assert stopped and stopped - t0 < limit + 0.15
    s.run(0.05, cmd=(0.05, 0.0))
    t1 = time.monotonic()
    s.run(0.6, cmd=(0.05, 0.0))
    assert not board.drives(t1)
    assert what in node.refusal() and any(x.startswith('GUARD STOP') and what in x for x in said)
    s.dead, t2 = set(), time.monotonic()
    resumed = s.run(3.0, cmd=(0.05, 0.0), stop_when=lambda: board.drives(t2))
    assert resumed and resumed - t2 > 0.9                # healthy for guard_settle first


def test_guard_long_outage_needs_estop(guarded):
    node, board = guarded
    node.guard_latch = 1.0
    s = Stack(node)
    s.run(1.6)
    s.run(0.5, cmd=(0.05, 0.0))
    s.dead = {SCAN}
    s.run(2.8, cmd=(0.05, 0.0))
    node.on_estop(Bool(data=True))
    node.on_estop(Bool(data=False))                      # too early: still blind
    s.dead, t0 = set(), time.monotonic()
    s.run(2.0, cmd=(0.05, 0.0))
    assert node.latched and not board.drives(t0) and 'LATCHED' in node.refusal()
    node.on_estop(Bool(data=False))                      # false alone does nothing
    assert node.latched
    node.on_estop(Bool(data=True))
    node.on_estop(Bool(data=False))
    s.run(0.6, cmd=(0.05, 0.0))
    assert not node.latched and board.drives(t0)


def test_guard_idle_outage_does_not_latch(guarded):
    node, board = guarded
    node.guard_latch = 1.0
    s = Stack(node)
    s.run(1.6)
    s.dead = {SCAN}
    s.run(2.5)
    s.dead = set()
    s.run(1.6)
    assert not node.refusal()


@pytest.mark.parametrize('camera_latch, latched', [(30.0, False), (1.0, True)])
def test_guard_pauses_for_a_camera_dropout(guarded, camera_latch, latched):
    node, board = guarded
    node.guard_latch, node.camera_latch = 1.0, camera_latch
    s = Stack(node)
    s.rates[CAM] = 15
    s.run(1.6)
    s.run(0.5, cmd=(0.05, 0.0))
    assert board.drives() and not node.refusal()
    s.dead = {CAM}
    assert s.run(3.0, cmd=(0.05, 0.0), stop_when=node.refusal)
    s.run(1.5, cmd=(0.05, 0.0))                          # longer than guard_latch
    s.dead, t0 = set(), time.monotonic()
    s.run(2.0, cmd=(0.05, 0.0))
    assert node.latched == latched and board.drives(t0) != latched


# ---------------------------------------------------------------- front stop
def test_front_hit():
    def hit(x, y):
        return tb.front_hit([math.hypot(x, y)], math.atan2(y, x), 0.0, 0.12, 0.095)
    assert hit(0.26, 0.0) == pytest.approx((0.26, 0.0))
    assert hit(0.16, 0.09) and hit(0.26, -0.09)
    assert not hit(0.28, 0.0) and not hit(0.2, 0.11) and not hit(-0.2, 0.0)
    assert tb.front_hit([math.inf, math.nan, 0.0], 0.0, 0.1, 0.12, 0.095) is None
    assert tb.will_hide(0.26, -0.03) and not tb.will_hide(0.26, 0.05)
    assert tb.no_forward((0.1, 0.1)) == (0.0, 0.0) and tb.no_forward((-0.1, -0.1)) == (-0.1, -0.1)
    assert tb.no_forward((-0.05, 0.05)) == (-0.05, 0.05)
    assert tb.no_forward((0.0, 0.1)) == pytest.approx((-0.05, 0.05))


def test_front_stop(bot):
    node, board = bot
    s = Stack(node)
    s.rates = {SCAN: 6}
    s.run(0.6, cmd=(0.05, 0.0))
    assert board.drives()
    s.points = [(10, 0.25)]
    s.run(0.3, cmd=(0.05, 0.0))
    t0 = time.monotonic()
    s.run(0.6, cmd=(0.05, 0.0))
    assert not board.drives(t0)
    s.run(0.6, cmd=(0.05, 0.8))                          # an arc becomes a turn in place
    d = board.drives(t0)
    assert d and all(left < 0 < right for left, right in d)
    t0 = time.monotonic()
    s.run(0.8, cmd=(-0.05, 0.0))
    d = board.drives(t0)
    assert any(left < 0 and right < 0 for left, right in d)
    s.points = []
    s.run(0.4)
    t0 = time.monotonic()
    s.run(0.6, cmd=(0.05, 0.0))
    assert board.drives(t0)


def test_front_stop_remembers_what_the_blind_sector_hides(bot):
    node, board = bot
    s = Stack(node)
    s.rates = {SCAN: 6}
    s.points = [(-8, 0.26)]
    s.run(0.4)
    s.points = []                                        # nearer than 0.25 m the LiDAR's filter removes it
    t0 = time.monotonic()
    s.run(0.8, cmd=(0.05, 0.0))
    assert not board.drives(t0)
    s.run(1.5, cmd=(-0.08, 0.0))
    s.run(0.4)
    t0 = time.monotonic()
    s.run(0.6, cmd=(0.05, 0.0))
    assert board.drives(t0)
