#!/usr/bin/env python3
"""
rover_bridge.py for the small test bot: motor board 'motor_esp32_test' over Wi-Fi.

    python3 testbot/scripts/testbot_bridge.py --ros-args -p port:=tcp://192.168.1.28:8888

Same topics as rover_bridge.py (/cmd_vel, /estop in; /odom, /rover/status out).
port is tcp://host:port (socket://host:port too) or a serial device path.
Lines: HELLO,1 / DRIVE,seq,left,right / STOP,seq; the board sends RC,ch5,l,r
(10 Hz on TCP) and stops by itself 300 ms after the last command. No encoders.

SPEED MAPPING. The motors only move at a high PWM, so speed is set mostly by
switching them on and off, not by the PWM.
  * Wheel speed while ON is taken as a straight line through two points:
    speed_at_turn_pwm (0.15 m/s) at turn_pwm (205) and max_wheel_speed
    (0.30 m/s, unverified) at PWM 255. This gives 0.06 m/s at pwm_min (175).
  * 0.15 m/s comes from the calibrated turn, 1.121 rad/s at PWM 205:
    1.121 * 0.10 / 2 = 0.056 m/s average, ASSUMED to have been measured with the
    motors pulsed 0.18 s on / 0.30 s off (duty 0.375). If it was in fact measured
    with continuous drive, the bot moves about 0.375 x as fast as commanded.
  * The faster wheel gets turn_pwm (more only if it must go faster than
    speed_at_turn_pwm) and duty = wanted speed / ON speed.
  * Duty up to pulse_on/(pulse_on+pulse_off): ON for pulse_on, the pause is
    stretched. Above that: pause of pulse_off, the ON part is stretched.
    So no pulse is shorter than pulse_on and no pause shorter than pulse_off.
  * The slower wheel of an arc gets a lower PWM (not under pwm_min) and, if that
    is still too fast, a shorter ON part.
  * Below min_wheel_speed (both wheels) the bridge sends STOP.
pulse_on:=0 or pulse_off:=0 means no pulsing: slow commands then run at least at
the pwm_min speed, and /odom says so.

ODOMETRY. The pose integrates the lines actually sent (ON speed while ON, zero
while OFF). The twist is the duty-weighted average, so an EKF does not see a
square wave. Both are zero when stopped, e-stopped or disconnected.

LINK. Motion needs RC lines. None for link_timeout s: STOP, close, reconnect.
/cmd_vel received while the link is down is dropped, so motion after a reconnect
needs a new message.

GUARD (guard:=true, the default). The shared mission and Nav2 use the latest TF
without looking at its age, so a dead node or a silent sensor leaves them driving
blind. No motion here unless all of these are fresh:
  /scan scan_timeout, /imu/data imu_timeout, /odometry/filtered odom_timeout,
  TF odom -> base_footprint odom_timeout, TF map -> odom tf_timeout,
  /camera/camera_info camera_timeout (only once seen, unless camera_required),
  TF arena -> map tf_timeout, but only once it has been seen: the mission turns
  to FIND the tags before it exists, and Nav2 alone does not need it. After that
  it must keep coming, because without it the arena pose freezes.
Fresh = the header stamp CHANGED within the limit and is not older than the limit.
slam_toolbox repeats map -> odom at 20 Hz with the stamp of the last scan + 0.3 s:
it advances with every scan, robot standing or not, and freezes when scans stop.
On a stop the command is forgotten and /cmd_vel is dropped until everything was
fresh for guard_settle s. If the outage lasted longer than guard_latch s and
something wanted to move before or during it, the stop is LATCHED until /estop true, then
false: by then the mission may have timed out of its leg and moved on.
An outage of the camera alone (it drops off USB) latches only after camera_latch s.

FRONT STOP (front_stop m, 0 = off; works without the guard too). Forward speed is
removed (turning and reversing stay) while a fresh /scan has a return between the
nose and front_stop ahead of it, across the body width + front_margin each side.
"""

import math
import os
import signal
import socket
import struct
import sys
import threading
import time
from types import SimpleNamespace

sys.path.append(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'scripts'))

import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import CameraInfo, Imu, LaserScan  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

from rover_bridge import RoverBridge, serial  # noqa: E402
from sensor_bridge import SELF_SECTORS, in_self_sector  # noqa: E402

# defaults that differ from rover_bridge.py (command line parameters still win)
DEFAULTS = {
    'port': 'tcp://192.168.1.28:8888',
    'protocol': 'drive',
    'rate': 10.0,
    'wheel_radius': 0.025,
    'track': 0.10,
    'max_linear': 0.10,          # m/s
    'max_angular': 1.2,          # rad/s
    'encoders': False,
    'publish_tf': False,         # the EKF owns odom -> base_footprint
    'max_wheel_speed': 0.30,     # m/s at pwm 255, not verified
    'pwm_limit': 255,
}

CAMERA = '/camera/camera_info'
STEP = 0.02                      # s, resolution of the pulse edges
BOARD_TIMEOUT = 0.3              # s, the firmware's own stop
NOSE, HALF_W = 0.15, 0.075       # m, the body from the LiDAR (over the middle of the bot)


class Link:
    """Lines over TCP (address = (host, port)) or a serial device (address = path)."""

    def __init__(self, address, baud, connect_timeout):
        self.buf = b''
        self.sock = self.dev = None
        if isinstance(address, tuple):
            self.sock = socket.create_connection(address, timeout=connect_timeout)
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.sock.settimeout(0.05)
        else:
            if serial is None:
                raise OSError('pyserial missing')
            self.dev = serial.Serial(address, baud, timeout=0.05, write_timeout=0.1)
            time.sleep(2.0)      # most Arduinos reset when the port opens
            self.dev.reset_input_buffer()

    def read_lines(self):
        """Complete lines received, waiting up to 50 ms. Raises OSError when the link is gone."""
        if self.sock is not None:
            try:
                data = self.sock.recv(4096)
                if not data:
                    raise ConnectionError('closed by the motor board')
            except socket.timeout:
                data = b''
        else:
            data = self.dev.read(self.dev.in_waiting or 1)
        *lines, self.buf = (self.buf + data).split(b'\n')
        self.buf = self.buf[-256:]
        return [ln.decode(errors='ignore').strip() for ln in lines]

    def write(self, data):
        if self.sock is not None:
            self.sock.sendall(data)
        else:
            self.dev.write(data)

    def close(self, abort=False):
        """abort: throw away unsent bytes, so that old DRIVE lines cannot arrive late."""
        try:
            if self.sock is not None:
                if abort:
                    self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack('ii', 1, 0))
                self.sock.close()
            else:
                self.dev.close()
        except OSError:
            pass


def parse_port(port):
    """'tcp://host:port' -> (host, port); anything without '://' is a serial path."""
    if '://' not in port:
        return port
    scheme, rest = port.split('://', 1)
    host, sep, num = rest.rstrip('/').rpartition(':')
    if scheme not in ('tcp', 'socket') or not sep or not host or not num.isdigit():
        raise ValueError(f'port must be tcp://host:port or a serial path, not {port!r}')
    return host.strip('[]'), int(num)


class Guard:
    """Which inputs are not fresh. limits = {name: s}; the names in `optional` count once seen."""

    def __init__(self, limits, optional=()):
        self.limits, self.optional = limits, optional
        self.seen = {}                   # name -> (header stamp, monotonic time it last changed)

    def note(self, name, stamp, now):
        """A message with this header stamp (s) arrived. A repeated stamp is not news."""
        if name in self.limits and (name not in self.seen or self.seen[name][0] != stamp):
            self.seen[name] = (stamp, now)

    def problems(self, now, clock):
        """now: monotonic; clock: ROS time, the clock of the stamps."""
        out = []
        for name, limit in self.limits.items():
            if name not in self.seen:
                if name not in self.optional:
                    out.append(f'{name} never seen')
                continue
            stamp, changed = self.seen[name]
            age = max(now - changed, clock - stamp)
            if age > limit:
                out.append(f'{name} {age:.1f} s old')
        return out


def front_hit(ranges, angle_min, angle_inc, reach, half):
    """Nearest scan point (x, y) ahead of the nose: x up to NOSE + reach, |y| up to half. Or None."""
    best = None
    for i, r in enumerate(ranges):
        if not 0.0 < r <= math.hypot(NOSE + reach, half):       # also drops inf and nan
            continue
        a = angle_min + i * angle_inc
        x, y = r * math.cos(a), r * math.sin(a)
        if NOSE - 0.02 <= x <= NOSE + reach and abs(y) <= half and (best is None or x < best[0]):
            best = (x, y)
    return best


def will_hide(x, y):
    """Would this point enter a self-filtered LiDAR sector within the next 8 cm forwards?"""
    return any(in_self_sector(math.atan2(y, x - d / 100), math.hypot(x - d / 100, y),
                              [(b, h + 1.0, m) for b, h, m in SELF_SECTORS]) for d in range(9))


def no_forward(pair):
    """Wheel speeds without their forward part; a turn or a reverse stays."""
    v = (pair[0] + pair[1]) / 2
    return (pair[0] - v, pair[1] - v) if v > 0 else tuple(pair)


class TestbotBridge(RoverBridge):
    def __init__(self):
        # state the reader thread (started by the parent's __init__) may touch
        self._configured = threading.Event()
        self._closing = False
        self.ready = False               # link open and RC lines arriving
        self.last_rc = 0.0
        self.applied = (0.0, 0.0)        # model wheel speeds of the last line sent
        self.sent = (0, 0)               # its pwm, rover frame
        self.sent_t = self.int_t = self.pub_t = 0.0
        self.pulse_t0 = None
        super().__init__()
        try:
            p = self.declare_parameter
            self.pwm_min = int(p('pwm_min', 175).value)
            self.pwm_max = min(int(p('pwm_max', 255).value), self.pwm_limit, 255)
            self.turn_pwm = int(p('turn_pwm', 205).value)
            self.turn_speed = float(p('speed_at_turn_pwm', 0.15).value)
            self.pulse_on = float(p('pulse_on', 0.18).value)
            self.pulse_off = float(p('pulse_off', 0.3).value)
            self.min_speed = float(p('min_wheel_speed', 0.004).value)
            self.link_timeout = float(p('link_timeout', 0.6).value)
            self.connect_timeout = float(p('connect_timeout', 2.0).value)
            if self.protocol != 'drive':
                raise ValueError("testbot_bridge only speaks protocol 'drive'")
            if not 0 < self.pwm_min <= self.pwm_max:
                raise ValueError(f'need 0 < pwm_min <= pwm_max, pwm_limit: {self.pwm_min}, {self.pwm_max}')
            if not (0 < self.turn_pwm < 255 and 0 < self.turn_speed < self.max_ws):
                raise ValueError('need turn_pwm < 255 and 0 < speed_at_turn_pwm < max_wheel_speed')
            self.address = parse_port(self.port)
            self.setup_guard(p)
        except Exception:
            self._closing = True
            self._configured.set()
            raise
        self.period = 1.0 / max(self.rate, 4.0)      # never more than 250 ms between lines
        self._configured.set()
        self.create_timer(STEP, self.tick)

    def declare_parameter(self, name, value=None, *args, **kwargs):
        return super().declare_parameter(name, DEFAULTS.get(name, value), *args, **kwargs)

    # ------------------------------------------------- guard and front stop
    def setup_guard(self, p):
        self.guard_on = bool(p('guard', True).value)
        self.scan_timeout = float(p('scan_timeout', 0.8).value)
        imu, odom, tf = (float(p(n, d).value) for n, d in
                         (('imu_timeout', 0.3), ('odom_timeout', 0.5), ('tf_timeout', 0.8)))
        self.guard_settle = float(p('guard_settle', 1.0).value)
        self.guard_latch = float(p('guard_latch', 5.0).value)
        self.front_stop = float(p('front_stop', 0.12).value)
        self.front_margin = float(p('front_margin', 0.02).value)
        camera = float(p('camera_timeout', 2.0).value)
        self.camera_latch = float(p('camera_latch', 30.0).value)
        optional = ('TF arena->map',)
        if not bool(p('camera_required', False).value):     # teleop needs no camera: it counts once seen
            optional += (CAMERA,)
        self.guard = Guard({'/scan': self.scan_timeout, '/imu/data': imu, '/odometry/filtered': odom,
                            'TF odom->base_footprint': odom, 'TF map->odom': tf, 'TF arena->map': tf,
                            CAMERA: camera}, optional=optional)
        self.camera_only = False         # nothing but the camera was missing during this outage
        now = time.monotonic()
        self.blind = ['starting'] if self.guard_on else []     # why motion is refused now
        self.blind_t0 = self.blind_last = now                  # first and latest unhealthy moment
        self.was_ok = False              # healthy at least once
        self.wanted = False              # something wanted to move before or during this outage
        self.latched = False
        self.scan_t = -math.inf
        self.front = None                # (hit x, y; pose x, y, th then; it may hide from the LiDAR)
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(LaserScan, '/scan', self.on_scan, newest)
        if self.guard_on:
            self.create_subscription(Imu, '/imu/data', lambda m: self.note('/imu/data', m.header), newest)
            self.create_subscription(Odometry, '/odometry/filtered',
                                     lambda m: self.note('/odometry/filtered', m.header), newest)
            self.create_subscription(TFMessage, '/tf', self.on_tf, 100)
            self.create_subscription(CameraInfo, CAMERA, lambda m: self.note(CAMERA, m.header), newest)
        else:
            self.get_logger().warn('guard:=false: the wheels turn even with every sensor dead')

    def note(self, name, header):
        self.guard.note(name, header.stamp.sec + header.stamp.nanosec * 1e-9, time.monotonic())

    def on_tf(self, msg):
        for t in msg.transforms:
            self.note(f"TF {t.header.frame_id.lstrip('/')}->{t.child_frame_id.lstrip('/')}", t.header)

    def on_scan(self, msg):
        self.note('/scan', msg.header)
        self.scan_t = time.monotonic()
        if self.front_stop <= 0:
            return
        hit = front_hit(msg.ranges, msg.angle_min, msg.angle_increment, self.front_stop,
                        HALF_W + self.front_margin)
        if hit is not None:
            if self.front is None:
                self.get_logger().warn(f'FRONT STOP: something {hit[0] - NOSE:.2f} m ahead of the nose')
            self.front = (*hit, self.x, self.y, self.th, will_hide(*hit))
        elif self.front is not None:
            _, _, x, y, th, hides = self.front
            back = (x - self.x) * math.cos(th) + (y - self.y) * math.sin(th)
            turned = abs(math.atan2(math.sin(self.th - th), math.cos(self.th - th)))
            # what went into the LiDAR's blind sector is still there until the bot backs off or turns
            if not hides or back > 0.03 or turned > 0.15:
                self.front = None
                self.get_logger().info('front clear')

    def front_blocked(self, now):
        return self.front is not None and now - self.scan_t <= self.scan_timeout

    def moving_now(self):
        return any(self.cmd) or any(self.out) or any(self.applied)

    def halt(self):
        """Wheels off now, nothing left to resume."""
        self.dead_reckon(time.monotonic())
        self.forget_motion()
        self.send_stop()

    def check_guard(self, now):
        if not self.guard_on:
            return
        bad = self.guard.problems(now, self.get_clock().now().nanoseconds * 1e-9)
        if bad:
            if not self.blind:
                self.blind_t0, self.wanted = now, self.moving_now()
                self.camera_only = True
                self.halt()
                self.get_logger().error('GUARD STOP: ' + ', '.join(bad))
                self.blind = bad
                self.status()
            self.blind, self.blind_last = bad, now
            self.camera_only = self.camera_only and all(x.startswith(CAMERA) for x in bad)
        elif self.blind and now - self.blind_last >= self.guard_settle:
            outage = self.blind_last - self.blind_t0
            self.blind = []
            latch = self.camera_latch if self.camera_only else self.guard_latch
            if self.was_ok and self.wanted and outage > latch:
                self.latched = True
                self.get_logger().error(f'GUARD LATCHED after {outage:.0f} s blind: sensors are back, but the '
                                        'wheels stay off until /estop true, then false (stop the mission first)')
            elif not self.latched:
                self.get_logger().info('guard: all inputs fresh, motion allowed')
            self.was_ok, self.wanted = True, False
            self.status()

    def refusal(self):
        """Why /cmd_vel is refused by the guard, or ''."""
        if self.blind:
            return 'GUARD STOP: ' + ', '.join(self.blind)
        return 'GUARD LATCHED: /estop true then false to release' if self.latched else ''

    def status(self):
        """The shared status text, with the reason in front when motion is refused."""
        if not self._configured.is_set():
            return
        real, got = self.status_pub, []
        self.status_pub = SimpleNamespace(publish=got.append)
        try:
            super().status()
        finally:
            self.status_pub = real
        why = self.refusal() or ('FRONT STOP' if self.front_blocked(time.monotonic()) else '')
        for msg in got:
            if why:
                msg.data = f'{why}; {msg.data}'
            elif not self.guard_on:
                msg.data += ', guard OFF'
            real.publish(msg)

    # ---------------------------------------------------------------- mapping
    def on_speed(self, pwm):
        """Model wheel speed (m/s) while driven at +-pwm."""
        slope = (self.max_ws - self.turn_speed) / (255 - self.turn_pwm)
        v = max(0.01, self.turn_speed + (abs(pwm) - self.turn_pwm) * slope)
        return math.copysign(v, pwm) if pwm else 0.0

    def pwm_for(self, speed):
        slope = (self.max_ws - self.turn_speed) / (255 - self.turn_pwm)
        pwm = self.turn_pwm + (speed - self.turn_speed) / slope
        return int(round(max(self.pwm_min, min(self.pwm_max, pwm))))

    def plan(self, left, right):
        """Wanted wheel speeds -> (pwm pair, on share per wheel, duty, average speeds)."""
        peak = max(abs(left), abs(right))
        if peak < self.min_speed:
            return (0, 0), (0.0, 0.0), 0.0, (0.0, 0.0)
        top = self.on_speed(self.pwm_max)
        if peak > top:
            left, right, peak = left * top / peak, right * top / peak, top
        base = max(self.pwm_min, min(self.pwm_max, max(self.turn_pwm, self.pwm_for(peak))))
        pulsed = self.pulse_on > 0 and self.pulse_off > 0
        duty = min(1.0, peak / self.on_speed(base)) if pulsed else 1.0
        pwm, share, avg = [0, 0], [0.0, 0.0], [0.0, 0.0]
        for i, v in enumerate((left, right)):
            if abs(v) < self.min_speed:
                continue
            want = self.on_speed(base) * abs(v) / peak          # while ON
            mag = base if abs(v) >= peak else self.pwm_for(want)
            share[i] = min(1.0, want / self.on_speed(mag)) if pulsed else 1.0
            pwm[i] = int(math.copysign(mag, v))
            avg[i] = duty * share[i] * self.on_speed(pwm[i])
        return tuple(pwm), tuple(share), duty, tuple(avg)

    def pulse(self, duty, now):
        """-> (length of the ON part, time since this pulse began)."""
        if duty >= 0.999:
            self.pulse_t0 = None
            return math.inf, 0.0
        if duty <= self.pulse_on / (self.pulse_on + self.pulse_off):
            on, period = self.pulse_on, self.pulse_on / duty
        else:
            on, period = self.pulse_off * duty / (1 - duty), self.pulse_off / (1 - duty)
        if self.pulse_t0 is None or now - self.pulse_t0 >= period:
            late = math.inf if self.pulse_t0 is None else now - self.pulse_t0 - period
            self.pulse_t0 = self.pulse_t0 + period if late < 2 * STEP else now
        return on, now - self.pulse_t0

    # ------------------------------------------------------------- ROS input
    def link_ok(self, now):
        return self.ready and self.ser is not None and now - self.last_rc <= self.link_timeout

    def on_cmd(self, msg):
        if not self.link_ok(time.monotonic()):
            return
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.angular.z)):
            self.cmd = (0.0, 0.0)
            return
        if self.blind or self.latched:
            self.wanted = self.wanted or bool(msg.linear.x or msg.angular.z)
            return
        super().on_cmd(msg)

    def on_estop(self, msg):
        if self.estop and not msg.data and self.latched:
            if self.blind:
                self.get_logger().error('guard stays latched: ' + ', '.join(self.blind))
            else:
                self.latched = False
                self.forget_motion()
                self.get_logger().warn('guard latch released by /estop')
        self.estop = msg.data
        if msg.data:
            self.get_logger().warn('E-STOP', throttle_duration_sec=1.0)
            self.dead_reckon(time.monotonic())
            self.out, self.applied, self.sent = [0.0, 0.0], (0.0, 0.0), (0, 0)
            self.v = self.w = 0.0
            self.send_stop()

    # ------------------------------------------------------------------ link
    def forget_motion(self):
        self.cmd, self.last_cmd, self.out = (0.0, 0.0), 0.0, [0.0, 0.0]
        self.applied, self.sent = (0.0, 0.0), (0, 0)
        self.v = self.w = 0.0

    def drop(self, link, why):
        """Close this link (if it is still the current one) and forget the motion."""
        with self.lock:
            if link is None or self.ser is not link:
                return
            self.ready = False
            self.ser = None
        self.forget_motion()
        self.manual, self.rc_pwm, self.hello = False, (0, 0), False
        try:
            self.seq += 1
            link.write(f'STOP,{self.seq}\n'.encode())
        except OSError:
            pass
        link.close(abort=True)
        if not self._closing:
            self.get_logger().error(f'motor link lost: {why}; reconnecting')

    def write(self, line):
        link = None
        try:
            with self.lock:
                link = self.ser
                if link is not None:
                    link.write((line + '\n').encode())
        except (OSError, TypeError, AttributeError) as e:
            self.drop(link, f'write failed: {e}')

    def connect(self):
        try:
            link = Link(self.address, self.baud, self.connect_timeout)
            link.write(b'HELLO,1\n')
        except (OSError, ValueError) as e:
            self.get_logger().warn(f'{self.port}: {e}; retrying', throttle_duration_sec=5.0)
            return False
        with self.lock:
            if self._closing:
                link.close()
                return False
            self.hello = False
            self.last_rc = time.monotonic()          # grace time for the first RC line
            self.ser = link
        self.get_logger().info(f'connected: {self.port}')
        return True

    def read_loop(self):
        self._configured.wait()
        while not self._closing and rclpy.ok():
            link = self.ser
            if link is None:
                if not self.connect():
                    time.sleep(0.5)
                continue
            try:
                for line in link.read_lines():
                    if line:
                        self.on_board_line(line)
            except (OSError, TypeError, AttributeError) as e:
                self.drop(link, f'read failed: {e}')
                time.sleep(0.2)
                continue
            if time.monotonic() - self.last_rc > self.link_timeout:
                self.drop(link, f'no RC line for {self.link_timeout} s')

    def on_board_line(self, line):
        f = line.split(',')
        if f[0] == 'ENC':                            # this board sends none
            return
        self.on_drive_line(line)
        if f[0] == 'RC' and len(f) == 4 and all(x.strip().lstrip('-').isdigit() for x in f[1:]):
            self.last_rc = time.monotonic()
            if not self.ready:
                self.forget_motion()                 # never resume an old command
                self.ready = True

    # ------------------------------------------------------------- main loop
    def dead_reckon(self, now):
        dt = min(now - self.int_t, BOARD_TIMEOUT)
        self.int_t = now
        if dt > 0:
            self.integrate(self.applied[0] * dt, self.applied[1] * dt, dt)

    def rc_speeds(self):
        """Wheel speeds while the transmitter drives (the board applies its pwm directly)."""
        return tuple(self.on_speed(v) if abs(v) >= self.pwm_min else 0.0
                     for v in self.hw_unmap(*self.rc_pwm))

    def tick(self):
        if not self._configured.is_set():
            return
        now = time.monotonic()
        dt = min(now - self.int_t, BOARD_TIMEOUT)
        self.dead_reckon(now)                        # what the last line did until now
        self.check_guard(now)
        ok = self.link_ok(now)
        stale = now - self.last_cmd > self.cmd_timeout
        target = (0.0, 0.0) if (stale or self.estop or not ok) else self.cmd
        if self.front_blocked(now):
            target, self.out = no_forward(target), list(no_forward(self.out))
        if self.estop or self.manual or not ok or self.blind or self.latched:
            self.out = [0.0, 0.0]
        else:
            step = self.max_acc * dt
            for i in (0, 1):
                self.out[i] += max(-step, min(step, target[i] - self.out[i]))
        pwm, share, duty, avg = self.plan(*self.out)
        if duty > 0:
            on, age = self.pulse(duty, now)
            pwm = tuple(p if age < on * s - 1e-3 else 0 for p, s in zip(pwm, share))
        if pwm != self.sent or now - self.sent_t >= self.period - STEP / 2:
            self.sent, self.sent_t = pwm, now
            if pwm == (0, 0):
                self.send_stop()
            else:
                a, b = self.hw_map(*pwm)
                self.seq += 1
                self.write(f'DRIVE,{self.seq},{a},{b}')
        if not self.link_ok(now):
            self.applied = avg = (0.0, 0.0)
        elif self.manual:
            self.applied = avg = self.rc_speeds()
        else:
            self.applied = tuple(self.on_speed(p) for p in self.sent)
        self.v = (avg[0] + avg[1]) / 2
        self.w = (avg[1] - avg[0]) / (self.track * self.track_scale)
        if now - self.pub_t >= self.period - STEP / 2:
            self.pub_t = now
            self.publish_odom()

    def destroy_node(self):
        with self.lock:
            self._closing = True
            link, self.ser = self.ser, None
            self.ready = False
        self._configured.set()
        self.reader.join(timeout=self.connect_timeout + 1.0)
        if link is not None:
            link.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = TestbotBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)     # don't cut the stop commands short
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
