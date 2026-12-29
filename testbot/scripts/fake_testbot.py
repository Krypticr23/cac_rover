#!/usr/bin/env python3
"""
Stand-in for the whole test bot, so that the real nodes run with no hardware.

    python3 testbot/scripts/fake_testbot.py --motor-port 18888 --sensor-port 18889
    testbot_bridge.py  --ros-args -p port:=tcp://127.0.0.1:18888
    sensor_bridge.py   --ros-args -p port:=tcp://127.0.0.1:18889

  motor port    the lines of firmware/motor_esp32_test (300 ms watchdog, RC at 10 Hz)
  sensor port   the lines of firmware/lidar_imu_esp32 (SCAN / P, IMU)
  ROS           /camera/image_raw, /camera/camera_info (the course's tags; do not start webcam_node)
                /fake/pose: the true pose, frame 'arena'

Both ports listen on 127.0.0.1 only.

World: the arena frame of config/arena_testbot.yaml (yaw counter-clockwise from +x),
a rectangular room `wall_margin` outside the arena, flat floor, no slip, no inertia.
Wheel speed follows testbot_bridge.py's model of the PWM, so the motion matches /odom.
The LiDAR sees only the walls; the camera sees only the tags.

Parameters: x, y, yaw_deg (start pose), wall_margin, lidar_noise (m), camera_fps
(0 = no camera), turn_pwm, speed_at_turn_pwm, max_wheel_speed, track.
"""
import argparse
import math
import os
import select
import signal
import socket
import sys
import threading
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import sensor_bridge as sb      # noqa: E402  mirror, yaw, range limits
import testbot_arena as arena   # noqa: E402  course and tags
import webcam_node as wc        # noqa: E402  calibration, CameraInfo

HOST = '127.0.0.1'
HOST_TIMEOUT = 0.3              # s, the motor firmware's watchdog
RC_PERIOD = 0.1                 # s
IMU_PERIOD = 0.02               # s
SCAN_HZ = 6.0
SCAN_POINTS = 360               # per revolution
SCAN_PACKETS = 12               # per revolution, each cast from the pose at that moment
LIDAR_YAW_DEG = 8.0             # sensor_bridge's default
CAMERA_X, CAMERA_Z = 0.12, 0.10  # testbot.urdf.xacro, level
TAG_BORDER = 0.18               # white quiet zone / black side (gen_markers.BORDER_FRACTION)
ROBOT_R = 0.08                  # the walls stop the middle of the bot here


# ---------------------------------------------------------------- world
class World:
    """True pose in the arena frame; moved by the motor board's PWM. Times are time.monotonic()."""

    def __init__(self, x=0.5, y=0.5, yaw=0.0, wall_margin=0.6, turn_pwm=205,
                 turn_speed=0.15, max_wheel_speed=0.30, track=0.10):
        self.x, self.y, self.yaw = float(x), float(y), float(yaw)
        self.yaw0 = self.yaw        # the BNO055's yaw zero is where it was switched on
        self.turn_pwm, self.turn_speed, self.max_ws = turn_pwm, turn_speed, max_wheel_speed
        self.track = track
        m = float(wall_margin)
        self.room = (-m, arena.ARENA_X + m, -m, arena.ARENA_Y + m)       # xmin, xmax, ymin, ymax
        self.pwm = (0, 0)
        self.last_host = -math.inf
        self.t = None
        self.lock = threading.RLock()

    def wheel_speed(self, pwm):
        """testbot_bridge.TestbotBridge.on_speed."""
        if not pwm:
            return 0.0
        slope = (self.max_ws - self.turn_speed) / (255 - self.turn_pwm)
        return math.copysign(max(0.01, self.turn_speed + (abs(pwm) - self.turn_pwm) * slope), pwm)

    def command(self, left, right, now):
        with self.lock:
            self.advance(now)
            self.pwm, self.last_host = (left, right), now

    def advance(self, now):
        """Move with the last command up to `now`, but not past the watchdog."""
        with self.lock:
            if self.t is None:
                self.t = now
            dt = min(now, self.last_host + HOST_TIMEOUT) - self.t
            self.t = max(self.t, now)
            if dt > 0:
                vl, vr = (self.wheel_speed(p) for p in self.pwm)
                ds = (vl + vr) / 2 * dt
                dth = (vr - vl) / self.track * dt
                x0, x1, y0, y1 = self.room
                self.x = min(max(self.x + ds * math.cos(self.yaw + dth / 2), x0 + ROBOT_R), x1 - ROBOT_R)
                self.y = min(max(self.y + ds * math.sin(self.yaw + dth / 2), y0 + ROBOT_R), y1 - ROBOT_R)
                self.yaw = math.atan2(math.sin(self.yaw + dth), math.cos(self.yaw + dth))
            if now >= self.last_host + HOST_TIMEOUT:
                self.pwm = (0, 0)

    def state(self, now):
        """-> (x, y, yaw, yaw rate)."""
        with self.lock:
            self.advance(now)
            vl, vr = (self.wheel_speed(p) for p in self.pwm)
            return self.x, self.y, self.yaw, (vr - vl) / self.track


# ---------------------------------------------------------------- LiDAR, IMU
def sensor_angle(robot_rad, mirror=True, yaw_deg=LIDAR_YAW_DEG):
    """Inverse of sensor_bridge.robot_angle: ROS angle -> the angle the sensor reports (deg, 0..360)."""
    a = math.degrees(robot_rad) - yaw_deg
    return (-a if mirror else a) % 360.0


def wall_distance(x, y, direction, room):
    """Distance from a point inside the room to its wall along `direction`."""
    x0, x1, y0, y1 = room
    c, s = math.cos(direction), math.sin(direction)
    tx = ((x1 if c > 0 else x0) - x) / c if abs(c) > 1e-9 else math.inf
    ty = ((y1 if s > 0 else y0) - y) / s if abs(s) > 1e-9 else math.inf
    return min(tx, ty)


def point_lines(world, pose, scan_id, first=0, count=SCAN_POINTS, noise=0.0, rng=None):
    """P lines for sensor angles first..first+count of one revolution. The LiDAR is over the bot's middle."""
    x, y, yaw = pose[:3]
    lines = []
    for i in range(first, first + count):
        deg = i * 360.0 / SCAN_POINTS
        a = sb.robot_angle(deg, True, LIDAR_YAW_DEG)
        r = wall_distance(x, y, yaw + a, world.room)
        if noise:
            r += float(rng.normal(0.0, noise))
        if 0.15 <= r <= 4.0:
            lines.append(f'P,{scan_id},{deg:.1f},{int(round(r * 1000))},40')
    return lines


def imu_line(yaw_rel, yaw_rate, t_us):
    """IMU line as the board sends it: gyro in deg/s, a level bot."""
    return (f'IMU,{t_us},{math.cos(yaw_rel / 2):.4f},0.0000,0.0000,{math.sin(yaw_rel / 2):.4f},'
            f'0.000,0.000,{math.degrees(yaw_rate):.3f},0.00,0.00,0.00,0.00,0.00,9.81,3,3,3,0')


# ---------------------------------------------------------------- camera
class Camera:
    """The tags as the bot's camera sees them, through the calibrated lens."""

    def __init__(self, calibration=None, markers=arena.MARKERS):
        cal = calibration or wc.load_calibration(wc.DEFAULT_CALIBRATION)
        self.cal = cal
        self.width, self.height = cal['width'], cal['height']
        self.K = np.array([[cal['fx'], 0, cal['cx']], [0, cal['fy'], cal['cy']], [0, 0, 1.0]])
        self.D = np.array(cal['dist'], dtype=float)
        # the ray (x, y, 1) behind every pixel of the distorted image
        u, v = np.meshgrid(np.arange(self.width, dtype=np.float64), np.arange(self.height, dtype=np.float64))
        px = np.stack([u.ravel(), v.ravel()], axis=1).reshape(-1, 1, 2)
        rays = cv2.undistortPointsIter(px, self.K, self.D, np.eye(3), np.eye(3),
                                       (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-9))
        self.rays = rays.reshape(self.height, self.width, 2).astype(np.float32)
        self.background = np.where(self.rays[..., 1] > 0, 90, 150).astype(np.uint8)   # floor, wall

        black = arena.TAG_BLACK
        self.half = black * (1 + 2 * TAG_BORDER) / 2
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        side = 160
        border = int(round(side * TAG_BORDER))
        self.px_per_m = side / black
        self.tags = []
        for tag_id, x, y, yaw in markers:
            if hasattr(cv2.aruco, 'generateImageMarker'):
                img = cv2.aruco.generateImageMarker(d, tag_id, side)
            else:
                img = cv2.aruco.drawMarker(d, tag_id, side)
            img = cv2.copyMakeBorder(img, border, border, border, border, cv2.BORDER_CONSTANT, value=255)
            n = np.array([math.cos(yaw), math.sin(yaw), 0.0])
            right = np.array([-math.sin(yaw), math.cos(yaw), 0.0])       # seen from the front
            self.tags.append((np.array([x, y, arena.TAG_CENTRE_Z]), n, right, img))
        s = np.linspace(-self.half, self.half, 9)
        e = np.full_like(s, self.half)
        self.outline = np.concatenate([np.stack(p, axis=1) for p in ((s, -e), (s, e), (-e, s), (e, s))])

    def extrinsics(self, pose):
        """-> (R arena->optical, camera position in the arena)."""
        x, y, yaw = pose[:3]
        c, s = math.cos(yaw), math.sin(yaw)
        R = np.array([[s, -c, 0.0],          # optical x: the bot's right
                      [0.0, 0.0, -1.0],      # optical y: down
                      [c, s, 0.0]])          # optical z: ahead
        return R, np.array([x + c * CAMERA_X, y + s * CAMERA_X, CAMERA_Z])

    def render(self, pose):
        """-> bgr8 image from the bot at pose (x, y, yaw)."""
        img = self.background.copy()
        R, C = self.extrinsics(pose)
        down = np.array([0.0, 0.0, -1.0])
        for centre, n, right, tex in sorted(self.tags, key=lambda t: -np.linalg.norm(t[0] - C)):
            if np.dot(n, C - centre) <= 0:
                continue                                  # seen from behind
            # plate (a right, b down, 1) -> camera coordinates
            H = np.column_stack([R @ right, R @ down, R @ (centre - C)])
            if abs(np.linalg.det(H)) < 1e-6:
                continue
            pts = np.column_stack([self.outline, np.ones(len(self.outline))]) @ H.T
            front = pts[:, 2] > 0.02
            if not front.any():
                continue
            if front.all():
                uv = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), self.K, self.D)[0].reshape(-1, 2)
                u0, v0 = np.floor(uv.min(axis=0)).astype(int) - 2
                u1, v1 = np.ceil(uv.max(axis=0)).astype(int) + 3
                u0, v0 = max(u0, 0), max(v0, 0)
                u1, v1 = min(u1, self.width), min(v1, self.height)
                if u0 >= u1 or v0 >= v1:
                    continue
            else:
                u0, v0, u1, v1 = 0, 0, self.width, self.height
            G = np.linalg.inv(H).astype(np.float32)
            rx, ry = self.rays[v0:v1, u0:u1, 0], self.rays[v0:v1, u0:u1, 1]
            qa, qb, qw = (G[k, 0] * rx + G[k, 1] * ry + G[k, 2] for k in range(3))
            hit = qw > 1e-6                               # the plate is ahead on this ray
            w = np.where(hit, qw, 1.0)
            a, b = qa / w, qb / w
            hit &= (np.abs(a) <= self.half) & (np.abs(b) <= self.half)
            mid = (tex.shape[0] - 1) / 2
            sample = cv2.remap(tex, a * np.float32(self.px_per_m) + np.float32(mid),
                               b * np.float32(self.px_per_m) + np.float32(mid),
                               cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
            roi = img[v0:v1, u0:u1]
            roi[hit] = sample[hit]
        return cv2.cvtColor(cv2.GaussianBlur(img, (3, 3), 0.7), cv2.COLOR_GRAY2BGR)


# ---------------------------------------------------------------- TCP
class LineServer:
    """One board on 127.0.0.1: text lines both ways, the newest client wins."""

    def __init__(self, port):
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.bind((HOST, port))
        self.listener.listen(2)
        self.port = self.listener.getsockname()[1]
        self.client = None
        self.rx = sb.LineBuffer()
        self.tx = b''
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def start(self):
        self.thread.start()
        return self

    def close(self):
        self.stop.set()
        if self.thread.is_alive():
            self.thread.join(timeout=2.0)
        self.drop()
        self.listener.close()

    def drop(self):
        if self.client is not None:
            self.client.close()
        self.client, self.tx = None, b''

    def send(self, *lines):
        """Whole lines only; dropped if the client does not keep up."""
        if self.client is not None and lines and len(self.tx) < 65536:
            self.tx += ''.join(ln + '\n' for ln in lines).encode()

    def flush(self):
        if self.client is None or not self.tx:
            return
        try:
            self.tx = self.tx[self.client.send(self.tx):]
        except BlockingIOError:
            pass
        except OSError:
            self.drop()

    def run(self):
        while not self.stop.is_set():
            socks = [self.listener] + ([self.client] if self.client else [])
            ready = select.select(socks, [], [], 0.005)[0]
            if self.listener in ready:
                conn, _ = self.listener.accept()
                self.drop()
                conn.setblocking(False)
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.client, self.rx = conn, sb.LineBuffer()
                self.on_connect()
            elif self.client is not None and self.client in ready:
                try:
                    data = self.client.recv(4096)
                except OSError:
                    data = b''
                if data:
                    for line in self.rx.feed(data):
                        self.on_line(line)
                else:
                    self.drop()
            self.tick(time.monotonic())
            self.flush()

    def on_connect(self):
        pass

    def on_line(self, line):
        pass

    def tick(self, now):
        pass


class MotorBoard(LineServer):
    def __init__(self, port, world):
        super().__init__(port)
        self.world = world
        self.rc_due = 0.0

    def on_connect(self):
        self.world.command(0, 0, time.monotonic())

    def on_line(self, line):
        now = time.monotonic()
        if line == 'HELLO,1':
            self.send('HELLO_ACK,1,ESP32_ROVER,1')
        elif line.startswith('PING,'):
            self.send('PONG,' + line[5:])
        elif line.startswith('DRIVE,'):
            try:
                seq, left, right = (int(v) for v in line.split(',')[1:])
            except ValueError:
                self.send('ERR,DRIVE_PARSE')
                return
            if not (-255 <= left <= 255 and -255 <= right <= 255):
                self.send('ERR,DRIVE_RANGE')
                return
            self.world.command(left, right, now)
            self.send(f'ACK,DRIVE,{seq},{left},{right}')
        elif line.startswith('STOP,'):
            self.world.command(0, 0, now)
            self.send('ACK,STOP,' + line[5:])
        else:
            self.send('ERR,UNKNOWN_COMMAND')

    def tick(self, now):
        self.world.advance(now)
        if now >= self.rc_due:
            self.rc_due = now + RC_PERIOD
            self.send('RC,0,0,0')            # no transmitter


class SensorBoard(LineServer):
    def __init__(self, port, world, noise=0.005):
        super().__init__(port)
        self.world = world
        self.noise = noise
        self.rng = np.random.default_rng(0)
        self.t0 = time.monotonic()
        self.imu_due = self.packet_due = 0.0
        self.scan_id = self.packet = 0

    def on_connect(self):
        self.send('STATUS,CONNECTED_SENSOR_BOARD')

    def on_line(self, line):
        if line == 'HELLO,1':
            self.send('HELLO_ACK,1,ESP32_SENSOR,1', 'CAPS,lidar=1,imu=1,imu_mode=IMUPLUS,fw=1')
        elif line.startswith('PING,'):
            self.send('PONG,' + line[5:])
        elif line:
            self.send('NACK,UNKNOWN,command')

    def tick(self, now):
        if self.client is None:
            return
        if now >= self.imu_due:
            self.imu_due = max(self.imu_due + IMU_PERIOD, now)
            _, _, yaw, rate = self.world.state(now)
            self.send(imu_line(yaw - self.world.yaw0, rate, int((now - self.t0) * 1e6)))
        if now >= self.packet_due:
            period = 1.0 / (SCAN_HZ * SCAN_PACKETS)
            self.packet_due = max(self.packet_due + period, now)
            if self.packet == 0:
                self.scan_id += 1
                self.send(f'SCAN,{self.scan_id},{SCAN_HZ:.2f}')
            n = SCAN_POINTS // SCAN_PACKETS
            self.send(*point_lines(self.world, self.world.state(now), self.scan_id, self.packet * n, n,
                                   self.noise, self.rng))
            self.packet = (self.packet + 1) % SCAN_PACKETS


# ---------------------------------------------------------------- node
def make_node(motor_port, sensor_port):
    from cv_bridge import CvBridge
    from geometry_msgs.msg import PoseStamped
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image

    class FakeTestbot(Node):
        def __init__(self):
            super().__init__('fake_testbot')
            any_type = ParameterDescriptor(dynamic_typing=True)

            def param(name, default):
                return float(self.declare_parameter(name, default, any_type).value)

            self.world = World(
                param('x', 0.5), param('y', 0.5), math.radians(param('yaw_deg', 0.0)),
                param('wall_margin', 0.6), param('turn_pwm', 205.0), param('speed_at_turn_pwm', 0.15),
                param('max_wheel_speed', 0.30), param('track', 0.10))
            noise = param('lidar_noise', 0.005)
            fps = param('camera_fps', 10.0)
            self.boards = []
            self.pose_pub = self.create_publisher(PoseStamped, '/fake/pose', 10)
            self.create_timer(0.05, self.publish_pose)
            if fps > 0:
                self.camera = Camera()
                self.cv_bridge = CvBridge()
                self.image_pub = self.create_publisher(Image, '/camera/image_raw', 1)
                self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 1)
                self.create_timer(1.0 / fps, self.publish_image)
            # listen last: the lens tables take a moment, and a client may connect at once
            self.boards = [MotorBoard(motor_port, self.world).start(),
                           SensorBoard(sensor_port, self.world, noise).start()]
            self.get_logger().info(f'fake test bot: motors {HOST}:{self.boards[0].port}, '
                                   f'sensors {HOST}:{self.boards[1].port}')

        def publish_pose(self):
            x, y, yaw, _ = self.world.state(time.monotonic())
            msg = PoseStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'arena'
            msg.pose.position.x, msg.pose.position.y = x, y
            msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.pose_pub.publish(msg)

        def publish_image(self):
            stamp = self.get_clock().now().to_msg()
            frame = self.camera.render(self.world.state(time.monotonic()))
            image = self.cv_bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            info = CameraInfo(**wc.camera_info_fields(self.camera.cal, self.camera.width, self.camera.height))
            for msg in (image, info):
                msg.header.stamp = stamp
                msg.header.frame_id = wc.FRAME_ID
            self.info_pub.publish(info)
            self.image_pub.publish(image)

        def destroy_node(self):
            for board in self.boards:
                board.close()
            super().destroy_node()

    return FakeTestbot()


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.utilities import remove_ros_args

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--motor-port', type=int, default=18888)
    ap.add_argument('--sensor-port', type=int, default=18889)
    args = ap.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = None
    try:
        node = make_node(args.motor_port, args.sensor_port)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
