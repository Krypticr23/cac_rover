"""fake_testbot.py: protocol and geometry round trips, and the real bridges against it (ROS_DOMAIN_ID 45)."""
import math
import os
import signal
import socket
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, '..', 'scripts')
sys.path.insert(0, SCRIPTS)

cv2 = pytest.importorskip('cv2')
np = pytest.importorskip('numpy')

import fake_testbot as ft       # noqa: E402
import sensor_bridge as sb      # noqa: E402
import testbot_arena as arena   # noqa: E402


# ---------------------------------------------------------------- motion
def drive(world, left, right, seconds, t=0.0):
    """Commands every 0.1 s, as a bridge sends them."""
    for _ in range(int(round(seconds / 0.1))):
        world.command(left, right, t)
        t += 0.1
    world.advance(t)
    return t


def test_pwm_moves_the_right_way():
    w = ft.World()
    drive(w, 205, 205, 1.0)
    assert (w.x, w.y, w.yaw) == (pytest.approx(0.65), pytest.approx(0.5), pytest.approx(0.0))
    w = ft.World()
    drive(w, -205, -205, 1.0)
    assert w.x == pytest.approx(0.35)
    w = ft.World()
    drive(w, -205, 205, 0.4)                 # right wheels forward = turn left (CCW)
    assert w.yaw == pytest.approx(1.2)
    assert (w.x, w.y) == (pytest.approx(0.5), pytest.approx(0.5))
    drive(w, 205, 205, 1.0, t=10.0)
    assert w.y > 0.6


def test_watchdog_stops():
    w = ft.World()
    w.command(205, 205, 0.0)
    w.advance(5.0)
    assert w.x == pytest.approx(0.5 + 0.15 * 0.3)
    assert w.state(6.0)[3] == 0.0 and w.pwm == (0, 0)


def test_speed_model_is_the_bridges():
    bridge = pytest.importorskip('testbot_bridge')
    me = SimpleNamespace(max_ws=0.30, turn_speed=0.15, turn_pwm=205)
    w = ft.World()
    for pwm in (-255, -205, -175, 0, 175, 190, 205, 230, 255):
        assert w.wheel_speed(pwm) == pytest.approx(bridge.TestbotBridge.on_speed(me, pwm))


# ---------------------------------------------------------------- TCP protocol
class Client:
    def __init__(self, port):
        self.s = socket.create_connection((ft.HOST, port), timeout=2.0)
        self.s.settimeout(0.05)
        self.buf = sb.LineBuffer()

    def send(self, line):
        self.s.sendall((line + '\n').encode())

    def read(self, seconds):
        lines, end = [], time.monotonic() + seconds
        while time.monotonic() < end:
            try:
                lines += self.buf.feed(self.s.recv(4096))
            except socket.timeout:
                pass
        return lines


def test_motor_protocol():
    w = ft.World()
    board = ft.MotorBoard(0, w).start()
    try:
        assert board.listener.getsockname()[0] == '127.0.0.1'
        c = Client(board.port)
        c.send('HELLO,1')
        c.send('DRIVE,1,205,205')
        c.send('DRIVE,2,300,0')
        c.send('STOPX')
        lines = c.read(1.0)
        for want in ('HELLO_ACK,1,ESP32_ROVER,1', 'ACK,DRIVE,1,205,205', 'ERR,DRIVE_RANGE', 'ERR,UNKNOWN_COMMAND'):
            assert want in lines
        assert 8 <= lines.count('RC,0,0,0') <= 12
        assert w.state(time.monotonic())[0] == pytest.approx(0.545, abs=0.005)      # the watchdog
        c.send('STOP,3')
        assert 'ACK,STOP,3' in c.read(0.2)
        c.s.close()
    finally:
        board.close()


def test_sensor_protocol_through_the_bridges_parser():
    board = ft.SensorBoard(0, ft.World(), noise=0.0).start()
    try:
        c = Client(board.port)
        c.send('HELLO,1')
        lines = c.read(1.0)
        c.s.close()
    finally:
        board.close()
    assert 'HELLO_ACK,1,ESP32_SENSOR,1' in lines
    asm, scans, imus = sb.ScanAssembler(), [], 0
    t = 0.0
    for line in lines:
        rec = sb.parse_line(line)
        if isinstance(rec, sb.ImuLine):
            imus += 1
            assert rec.accel == (0.0, 0.0, 9.81)
        elif isinstance(rec, (sb.Point, sb.ScanStart)):
            t += 0.0005
            scan = asm.add(rec, t)
            if scan:
                scans.append(scan)
    assert len(scans) >= 4 and 35 <= imus <= 55


# ---------------------------------------------------------------- LiDAR, IMU geometry
@pytest.mark.parametrize('pose', [(0.5, 0.5, 0.0), (1.7, 2.2, 2.1), (3.1, 0.9, -1.3)])
def test_scan_round_trip(pose):
    w = ft.World()
    pts = []
    for line in ft.point_lines(w, pose, 1):
        rec = sb.parse_line(line)
        pts.append((rec.angle_deg, rec.dist_mm))
    ranges = sb.scan_ranges(pts)
    seen = [(-math.pi + i * math.pi / 180, r) for i, r in enumerate(ranges) if math.isfinite(r)]
    assert len(seen) > 250
    x0, x1, y0, y1 = w.room
    assert (x0, x1, y0, y1) == pytest.approx((-0.6, 4.6, -0.6, 3.6))
    for a, r in seen:
        px = pose[0] + r * math.cos(pose[2] + a)
        py = pose[1] + r * math.sin(pose[2] + a)
        assert min(abs(px - x0), abs(px - x1), abs(py - y0), abs(py - y1)) < 0.003


def test_sensor_angle_inverts_the_bridge():
    for mirror in (True, False):
        for a in (-3.0, -1.0, 0.0, 0.5, 2.9):
            assert sb.robot_angle(ft.sensor_angle(a, mirror, 8.0), mirror, 8.0) == pytest.approx(a)


def test_imu_line():
    rec = sb.parse_line(ft.imu_line(0.7, 1.5, 123))
    f = sb.imu_fields(rec)
    qx, qy, qz, qw = f['orientation']
    assert 2 * math.atan2(qz, qw) == pytest.approx(0.7, abs=1e-3)
    assert f['angular_velocity'][2] == pytest.approx(1.5, abs=1e-3)


# ---------------------------------------------------------------- camera
@pytest.fixture(scope='module')
def camera():
    return ft.Camera()


def detect(img):
    """Sub-pixel corners: tests the rendering, not the noise of the detector's default corners."""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        prm = cv2.aruco.DetectorParameters()
        prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        prm.cornerRefinementWinSize = 2
        corners, ids, _ = cv2.aruco.ArucoDetector(d, prm).detectMarkers(img)
    else:
        prm = cv2.aruco.DetectorParameters_create()
        prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        prm.cornerRefinementWinSize = 2
        corners, ids, _ = cv2.aruco.detectMarkers(img, d, parameters=prm)
    return {} if ids is None else {int(i): c.reshape(4, 2).astype(float) for c, i in zip(corners, ids.ravel())}


@pytest.mark.parametrize('pose', [
    (1.0, 0.5, math.pi),            # tags 0 and 1 ahead
    (1.5, 0.8, math.pi + 0.15),
    (0.65, 0.9, -math.pi / 2),      # tag 2 ahead
    (2.6, 0.6, math.pi),            # far
])
def test_tags_detected_and_pose_recovered(camera, pose):
    pytest.importorskip('rclpy')
    corners_of = arena._module('marker_localizer').tag_corners_arena      # the localizer's own geometry
    img = camera.render(pose)
    assert img.shape == (720, 1280, 3) and img.dtype == np.uint8
    found = detect(img)
    assert found
    R, C = camera.extrinsics(pose)
    for tag_id, x, y, yaw in arena.MARKERS:
        if tag_id not in found:
            continue
        obj = corners_of(x, y, yaw, arena.TAG_BLACK, arena.TAG_CENTRE_Z, 0.0)
        want = cv2.projectPoints((obj - C) @ R.T, np.zeros(3), np.zeros(3), camera.K, camera.D)[0].reshape(4, 2)
        assert np.abs(found[tag_id] - want).max() < 2.0
    obj = np.concatenate([corners_of(x, y, yaw, arena.TAG_BLACK, arena.TAG_CENTRE_Z, 0.0)
                          for i, x, y, yaw in arena.MARKERS if i in found])
    imgp = np.concatenate([found[i] for i, *_ in arena.MARKERS if i in found])
    ok, rvec, tvec = cv2.solvePnP(obj, imgp, camera.K, camera.D, flags=cv2.SOLVEPNP_SQPNP)
    assert ok
    got = (-cv2.Rodrigues(rvec)[0].T @ tvec).ravel()
    assert np.linalg.norm(got - C) < 0.05


def test_both_start_wall_tags_seen(camera):
    assert set(detect(camera.render((1.3, 0.6, math.pi)))) >= {0, 1}
    assert not detect(camera.render((1.0, 0.5, 0.0)))          # facing away


# ---------------------------------------------------------------- the real bridges against the fake
def free_port():
    with socket.socket() as s:
        s.bind((ft.HOST, 0))
        return s.getsockname()[1]


@pytest.mark.parametrize('check, start_x', [('drive', 0.5), ('wall', 4.1)])
def test_real_bridges_run_against_the_fake(tmp_path, check, start_x):
    pytest.importorskip('rclpy')
    env = dict(os.environ, ROS_DOMAIN_ID='45', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               ROS_LOG_DIR=str(tmp_path))
    motor, sensor = free_port(), free_port()
    cmds = [['fake_testbot.py', '--motor-port', str(motor), '--sensor-port', str(sensor),
             '--ros-args', '-p', 'lidar_noise:=0', '-p', f'x:={start_x}'],
            ['testbot_bridge.py', '--ros-args', '-p', f'port:=tcp://127.0.0.1:{motor}',
             '-p', 'guard:=false'],               # no EKF or SLAM here
            ['sensor_bridge.py', '--ros-args', '-p', f'port:=tcp://127.0.0.1:{sensor}']]
    procs = []
    try:
        for c in cmds:
            procs.append(subprocess.Popen([sys.executable, os.path.join(SCRIPTS, c[0])] + c[1:], env=env))
        done = subprocess.run([sys.executable, os.path.abspath(__file__), check], env=env, timeout=90,
                              capture_output=True, text=True)
        assert done.returncode == 0, done.stdout + done.stderr
        print(done.stdout)
    finally:
        for p in procs:
            p.send_signal(signal.SIGINT)
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()


def checker(check):
    """Runs in its own process: drive into the wall (it must stop), or drive, turn, and compare /odom and the IMU with the fake's true pose."""
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan

    rclpy.init()
    node = rclpy.create_node('fake_check')
    last, count = {}, {}

    def sub(kind, topic):
        def cb(msg):
            last[topic] = msg
            count[topic] = count.get(topic, 0) + 1
        node.create_subscription(kind, topic, cb, 10)

    for kind, topic in ((PoseStamped, '/fake/pose'), (Odometry, '/odom'), (LaserScan, '/scan'), (Imu, '/imu/data'),
                        (Image, '/camera/image_raw'), (CameraInfo, '/camera/camera_info')):
        sub(kind, topic)
    pub = node.create_publisher(Twist, '/cmd_vel', 10)

    def spin(seconds, v=0.0, w=0.0):
        end = time.monotonic() + seconds
        due = 0.0
        while time.monotonic() < end:
            if time.monotonic() >= due:
                due = time.monotonic() + 0.1
                t = Twist()
                t.linear.x, t.angular.z = v, w
                pub.publish(t)
            rclpy.spin_once(node, timeout_sec=0.02)

    def yaw(q):
        return 2 * math.atan2(q.z, q.w)

    end = time.monotonic() + 30
    while len(last) < 6 and time.monotonic() < end:
        spin(0.2)
    assert len(last) == 6, f'topics missing, got {sorted(last)}'
    spin(1.0)
    if check == 'wall':                                  # wall at x 4.6, nose 0.15 ahead of the middle
        spin(8.0, v=0.10)
        gap = 4.6 - last['/fake/pose'].pose.position.x - 0.15
        print('gap to the wall', gap)
        assert 0.05 < gap < 0.13
        spin(2.0, v=-0.10)
        assert 4.6 - last['/fake/pose'].pose.position.x - 0.15 > gap + 0.1
        node.destroy_node()
        rclpy.shutdown()
        return
    spin(4.0, v=0.08)
    spin(1.5)
    p, o = last['/fake/pose'].pose, last['/odom'].pose.pose
    print('straight: true', p.position.x - 0.5, p.position.y - 0.5, 'odom', o.position.x, o.position.y)
    assert p.position.x - 0.5 > 0.2
    assert math.hypot(p.position.x - 0.5 - o.position.x, p.position.y - 0.5 - o.position.y) < 0.03
    spin(2.0, w=0.8)
    spin(1.5)
    p, o = last['/fake/pose'].pose, last['/odom'].pose.pose
    imu = yaw(last['/imu/data'].orientation)
    print('turn: true', yaw(p.orientation), 'odom', yaw(o.orientation), 'imu', imu)
    assert yaw(p.orientation) > 0.8
    assert abs(yaw(p.orientation) - yaw(o.orientation)) < 0.2
    assert abs(yaw(p.orientation) - imu) < 0.02
    assert count['/scan'] > 30 and count['/camera/image_raw'] > 20
    assert sum(map(math.isfinite, last['/scan'].ranges)) > 250
    assert last['/camera/image_raw'].encoding == 'bgr8'
    assert last['/camera/image_raw'].header.frame_id == 'camera_optical_frame'
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    checker(sys.argv[1])
