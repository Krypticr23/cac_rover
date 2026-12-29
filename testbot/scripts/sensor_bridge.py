#!/usr/bin/env python3
"""Sensor ESP32 (Delta2C LiDAR + BNO055, firmware/lidar_imu_esp32) -> /scan and /imu/data.

The parsing half (top of the file) is plain Python: no ROS, no hardware. Lines used:
  SCAN,<id>,<speed_hz>                       start of a revolution
  P,<id>,<angle_deg>,<dist_mm>,<quality>[,<micros>]
  IMU,<ts_us>,qw,qx,qy,qz,gx,gy,gz,lx,ly,lz,ax,ay,az,sys,gyro,accel,mag     (or the 10-field form without vectors)
  HELLO_ACK,...  STATUS,...
"""
import glob
import math
import os
import socket
import threading
import time
from collections import namedtuple

try:
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import Imu, LaserScan
except ImportError:                      # the parsing functions work without ROS
    rclpy = None
    Node = object

# bearing_deg, half_deg, max_m: parts of the bot the LiDAR sees (robot frame, from the LiDAR)
SELF_SECTORS = ((-8.0, 4.0, 0.25), (173.0, 4.0, 0.20))
GYRO_SCALE = 0.017453                    # this board sends deg/s

Point = namedtuple('Point', 'scan_id angle_deg dist_mm quality')
ScanStart = namedtuple('ScanStart', 'scan_id speed_hz')
# q = (w, x, y, z); gyro/accel None in the short form; ts_us = the board's micros(), 32 bit
ImuLine = namedtuple('ImuLine', 'q gyro accel cal ts_us')
Scan = namedtuple('Scan', 'points stamp scan_time')        # points = [(sensor angle deg, dist mm)]


# ---------------------------------------------------------------- pure parsing
def parse_line(line):
    """One text line -> Point, ScanStart, ImuLine, 'HELLO_ACK', ('STATUS', text), or None for anything else."""
    try:
        p = line.strip().split(',')
        kind = p[0]
        if kind == 'P' and len(p) in (5, 6):
            sid, ang, dist, quality = int(p[1]), float(p[2]), float(p[3]), int(p[4])
            if not (0.0 <= ang <= 360.0 and 0.0 < dist < 20000.0):
                return None
            return Point(sid, ang, dist, quality)
        if kind == 'SCAN' and len(p) == 3:
            speed = float(p[2])
            return ScanStart(int(p[1]), speed) if math.isfinite(speed) else None
        if kind == 'IMU' and len(p) in (10, 19):
            return _parse_imu(p)
        if kind == 'HELLO_ACK':
            return 'HELLO_ACK'
        if kind == 'STATUS' and len(p) > 1:
            return ('STATUS', ','.join(p[1:]))
    except (ValueError, IndexError, AttributeError):
        pass
    return None


def _parse_imu(p):
    ts_us = int(p[1])
    n_values = 13 if len(p) == 19 else 4
    v = [float(x) for x in p[2:2 + n_values]]
    cal = tuple(int(x) for x in p[2 + n_values:])
    if not all(math.isfinite(x) for x in v):
        return None
    norm = math.sqrt(sum(x * x for x in v[:4]))
    if abs(norm - 1.0) > 0.2:
        return None
    q = tuple(x / norm for x in v[:4])
    if len(p) == 10:
        return ImuLine(q, None, None, cal, ts_us)
    return ImuLine(q, tuple(v[4:7]), tuple(v[10:13]), cal, ts_us)      # v[7:10] is gravity-free acceleration: not used


def robot_angle(angle_deg, mirror, yaw_deg):
    """Sensor angle (deg) -> ROS angle (rad, CCW from the robot's front, in [-pi, pi)). mirror: sensor angles run clockwise."""
    a = math.radians(-angle_deg if mirror else angle_deg) + math.radians(yaw_deg)
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def in_self_sector(angle, r, sectors):
    for bearing_deg, half_deg, max_m in sectors:
        d = angle - math.radians(bearing_deg)
        if abs(math.atan2(math.sin(d), math.cos(d))) <= math.radians(half_deg) and r <= max_m:
            return True
    return False


def scan_ranges(points, bins=360, mirror=True, yaw_deg=8.0, min_range=0.15, max_range=4.0, sectors=SELF_SECTORS):
    """[(sensor angle deg, dist mm)] -> `bins` ranges (m). Index i is at angle -pi + i * 2 pi / bins; inf = no return."""
    ranges = [math.inf] * bins
    inc = 2.0 * math.pi / bins
    for angle_deg, dist_mm in points:
        r = dist_mm / 1000.0
        if not min_range <= r <= max_range:
            continue
        a = robot_angle(angle_deg, mirror, yaw_deg)
        if in_self_sector(a, r, sectors):
            continue
        i = int(round((a + math.pi) / inc)) % bins
        ranges[i] = min(ranges[i], r)
    return ranges


class ScanAssembler:
    """Feed parsed SCAN / P records with their arrival time; returns a Scan when a revolution is complete.

    Points before the first SCAN marker are a partial revolution and are dropped."""

    def __init__(self, min_points=20, max_scan_time=1.0):
        self.min_points = min_points
        self.max_scan_time = max_scan_time
        self.reset()

    def reset(self):
        self.scan_id = None
        self.start = 0.0
        self.points = []

    def add(self, rec, t):
        if isinstance(rec, ScanStart):
            return self._begin(rec.scan_id, t)
        if isinstance(rec, Point) and self.scan_id is not None:
            done = self._begin(rec.scan_id, t) if rec.scan_id != self.scan_id else None      # SCAN line lost
            self.points.append((rec.angle_deg, rec.dist_mm))
            return done
        return None

    def _begin(self, scan_id, t):
        done = None
        dt = t - self.start
        if self.scan_id is not None and len(self.points) >= self.min_points and 0.0 < dt <= self.max_scan_time:
            done = Scan(self.points, self.start, dt)
        self.scan_id, self.start, self.points = scan_id, t, []
        return done


class LineBuffer:
    """Bytes -> complete text lines; an endless line without newline (noise, wrong baud) is thrown away."""

    def __init__(self, limit=4096):
        self.limit = limit
        self.buf = b''

    def feed(self, data):
        *lines, self.buf = (self.buf + data).split(b'\n')
        if len(self.buf) > self.limit:
            self.buf = b''
        return [x.decode('ascii', errors='replace').strip() for x in lines]


class YawTracker:
    """A yaw that goes on where it was when the BNO055 starts again at its own zero.

    fix() returns the quaternion with the accumulated yaw. A step is not counted when
      * the board said it (re)started the BNO055 (restarted()), or its clock went back (reboot),
      * it follows more than MAX_GAP s without IMU lines, or
      * it is bigger than the bot could turn in that time.
    A turn made inside a long gap is therefore lost too; the guard in testbot_bridge.py stops the
    wheels imu_timeout after the last line, so that is at most about 20 deg, for SLAM to correct."""
    MAX_GAP = 1.0                         # s
    MAX_RATE = 8.0                        # rad/s; the wheels reach 6 at PWM 255
    MAX_STEP = 1.0                        # rad, in one accepted gap

    def __init__(self):
        self.last = None                  # (raw yaw, board s, host s)
        self.offset = 0.0
        self.fresh_start = False
        self.dropped = None               # (step in rad, why) of the last line, for the log

    def restarted(self):
        self.fresh_start = True

    def fix(self, rec, t):
        """t: monotonic s when the line arrived."""
        w, x, y, z = rec.q
        raw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.dropped = None
        if self.last is not None:
            raw0, ts0, t0 = self.last
            host = t - t0
            board = ((rec.ts_us - ts0) % 2 ** 32) * 1e-6        # micros() wraps every 71.6 min
            step = math.atan2(math.sin(raw - raw0), math.cos(raw - raw0))
            why = None
            if self.fresh_start:
                why = 'BNO055 started again'
            elif board - host > 60.0:                           # backwards, seen modulo 2^32
                why = 'the board rebooted'
            elif board > self.MAX_GAP:                          # not host: lines can arrive late, in bursts
                why = f'after {board:.1f} s of silence'
            elif abs(step) > min(self.MAX_RATE * board + 0.05, self.MAX_STEP):
                why = 'faster than the bot can turn'
            if why:
                self.offset -= step
                self.dropped = (step, why)
        self.last, self.fresh_start = (raw, rec.ts_us, t), False
        c, s = math.cos(self.offset / 2), math.sin(self.offset / 2)
        return (c * w - s * z, c * x - s * y, c * y + s * x, c * z + s * w)      # world-frame yaw offset * q


def imu_fields(rec, gyro_scale=GYRO_SCALE):
    """ImuLine -> dict of the sensor_msgs/Imu contents. A covariance starting with -1 means 'no data'.

    The BNO055 quaternion is sensor->world with z up, so its yaw is CCW positive as ROS wants."""
    w, x, y, z = rec.q
    # no magnetometer: yaw drifts (more while the gyro is not calibrated); roll and pitch are held by gravity
    yaw_var = 0.05 ** 2 if rec.cal[1] >= 3 else 0.3 ** 2
    out = dict(orientation=(x, y, z, w), orientation_covariance=_diag(0.02 ** 2, 0.02 ** 2, yaw_var))
    if rec.gyro is None:
        out['angular_velocity'] = (0.0, 0.0, 0.0)
        out['angular_velocity_covariance'] = [-1.0] + [0.0] * 8
    else:
        out['angular_velocity'] = tuple(g * gyro_scale for g in rec.gyro)
        out['angular_velocity_covariance'] = _diag(*[0.02 ** 2] * 3)
    if rec.accel is None:
        out['linear_acceleration'] = (0.0, 0.0, 0.0)
        out['linear_acceleration_covariance'] = [-1.0] + [0.0] * 8
    else:
        out['linear_acceleration'] = tuple(rec.accel)
        out['linear_acceleration_covariance'] = _diag(*[0.3 ** 2] * 3)
    return out


def _diag(a, b, c):
    return [a, 0.0, 0.0, 0.0, b, 0.0, 0.0, 0.0, c]


def resolve_port(port, by_id='/dev/serial/by-id'):
    """'auto' -> the first CH340 (USB vendor 1a86) under by_id, else /dev/ttyUSB0. Anything else is returned unchanged."""
    if port != 'auto':
        return port
    for path in sorted(glob.glob(os.path.join(by_id, '*'))):
        name = os.path.basename(path).lower()
        if '1a86' in name or 'ch340' in name:
            return path
    return '/dev/ttyUSB0'


# ---------------------------------------------------------------- link
class SerialLink:
    def __init__(self, port, baud):
        import serial
        self.ser = serial.Serial(baudrate=baud, timeout=0.02, write_timeout=0.5, exclusive=True)
        self.ser.port = port
        self.ser.dtr = False              # do not hold the ESP32 in reset / boot mode
        self.ser.rts = False
        self.ser.open()

    def read(self):
        return self.ser.read(max(1, self.ser.in_waiting))

    def write(self, data):
        self.ser.write(data)

    def close(self):
        self.ser.close()


class TcpLink:
    def __init__(self, url):
        host, _, port = url[len('tcp://'):].rpartition(':')
        self.sock = socket.create_connection((host, int(port)), timeout=3.0)
        self.sock.settimeout(0.02)

    def read(self):
        try:
            data = self.sock.recv(4096)
        except socket.timeout:
            return b''
        if not data:
            raise ConnectionError('closed by the board')
        return data

    def write(self, data):
        self.sock.sendall(data)

    def close(self):
        self.sock.close()


def open_link(port, baud):
    return TcpLink(port) if port.startswith('tcp://') else SerialLink(port, baud)


# ---------------------------------------------------------------- node
class SensorBridge(Node):
    SILENCE_S = 5.0                       # reopen after this long without a byte

    def __init__(self):
        super().__init__('sensor_bridge')
        any_type = ParameterDescriptor(dynamic_typing=True)          # so that yaw:=8 (an integer) is accepted

        def param(name, default):
            return self.declare_parameter(name, default, any_type).value

        self.port = str(param('port', 'auto'))
        self.baud = int(param('baud', 921600))
        self.bins = int(param('bins', 360))
        self.mirror = bool(param('lidar_mirror', True))
        self.yaw_deg = float(param('lidar_yaw_deg', 8.0))
        self.min_range = float(param('min_range', 0.15))
        self.max_range = float(param('max_range', 4.0))
        flat = [float(v) for v in param('self_sectors', [v for s in SELF_SECTORS for v in s])]
        if len(flat) % 3:
            raise ValueError('self_sectors: bearing_deg, half_deg, max_m for each sector')
        self.sectors = [tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)]
        self.gyro_scale = float(param('gyro_scale', GYRO_SCALE))
        self.imu_period = 1.0 / float(param('imu_rate_hz', 50.0))
        self.imu_due = 0.0
        self.yaw = YawTracker()           # kept over reconnects
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.assembler = ScanAssembler()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _run(self):
        last_error = None
        while not self.stop.is_set():
            link = None
            try:
                port = resolve_port(self.port)
                link = open_link(port, self.baud)
                self.get_logger().info(f'sensor board: opened {port}')
                last_error = None
                self._read(link)
            except Exception as e:  # noqa: BLE001  unplugged, busy, refused ...
                if not self.stop.is_set() and str(e) != last_error:
                    last_error = str(e)
                    self.get_logger().warning(f'sensor board link: {e}; retrying')
            finally:
                if link is not None:
                    try:
                        link.close()
                    except Exception:  # noqa: BLE001
                        pass
            self.stop.wait(1.0)

    def _read(self, link):
        self.assembler.reset()
        lines = LineBuffer()
        greeted = False
        next_hello = 0.0
        last_rx = time.monotonic()
        while not self.stop.is_set():
            mono = time.monotonic()
            if not greeted and mono >= next_hello:          # repeated: the board may still be booting
                link.write(b'HELLO,1\n')
                next_hello = mono + 1.0
            data = link.read()
            if not data:
                if mono - last_rx > self.SILENCE_S:
                    raise TimeoutError(f'no data for {self.SILENCE_S:.0f} s')
                continue
            last_rx = mono
            t = self._now()
            for line in lines.feed(data):
                rec = parse_line(line)
                if rec == 'HELLO_ACK':
                    greeted = True
                elif isinstance(rec, ImuLine):
                    self._publish_imu(rec, t)
                elif isinstance(rec, (Point, ScanStart)):
                    scan = self.assembler.add(rec, t)
                    if scan is not None:
                        self._publish_scan(scan)
                elif rec is not None:
                    self.get_logger().info(f'sensor board: {rec[1]}')
                    if rec[1].startswith(('BNO055', 'SENSOR_BOARD_BOOT')):
                        self.yaw.restarted()

    def _publish_scan(self, scan):
        msg = LaserScan()
        msg.header.stamp = _stamp(scan.stamp)
        msg.header.frame_id = 'lidar_link'
        inc = 2.0 * math.pi / self.bins
        msg.angle_min = -math.pi
        msg.angle_max = -math.pi + inc * (self.bins - 1)
        msg.angle_increment = inc
        msg.time_increment = 0.0          # mirrored: time runs against the bin order, so no per-ray time is claimed
        msg.scan_time = float(scan.scan_time)
        msg.range_min = self.min_range
        msg.range_max = self.max_range
        msg.ranges = scan_ranges(scan.points, self.bins, self.mirror, self.yaw_deg, self.min_range, self.max_range,
                                 self.sectors)
        self.scan_pub.publish(msg)

    def _publish_imu(self, rec, t):
        rec = rec._replace(q=self.yaw.fix(rec, time.monotonic()))
        if self.yaw.dropped and abs(self.yaw.dropped[0]) > 0.02:
            step, why = self.yaw.dropped
            self.get_logger().warning(f'IMU yaw step of {math.degrees(step):.0f} deg not used: {why}',
                                      throttle_duration_sec=0.5)
        if t < self.imu_due - 0.004:      # the firmware can send up to 100 Hz
            return
        self.imu_due = max(self.imu_due + self.imu_period, t)
        f = imu_fields(rec, self.gyro_scale)
        msg = Imu()
        msg.header.stamp = _stamp(t)
        msg.header.frame_id = 'imu_link'
        o, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
        o.x, o.y, o.z, o.w = f['orientation']
        w.x, w.y, w.z = f['angular_velocity']
        a.x, a.y, a.z = f['linear_acceleration']
        msg.orientation_covariance = f['orientation_covariance']
        msg.angular_velocity_covariance = f['angular_velocity_covariance']
        msg.linear_acceleration_covariance = f['linear_acceleration_covariance']
        self.imu_pub.publish(msg)

    def destroy_node(self):
        self.stop.set()
        self.thread.join(timeout=4.0)
        super().destroy_node()


def _stamp(t):
    from builtin_interfaces.msg import Time
    sec, nanosec = divmod(int(t * 1e9), 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)


def main():
    if rclpy is None:
        raise SystemExit('ROS 2 is not sourced')
    rclpy.init()
    node = SensorBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
