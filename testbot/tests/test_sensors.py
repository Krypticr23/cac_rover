"""sensor_bridge.py and webcam_node.py without hardware (the parsing part also without ROS)."""
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))

import sensor_bridge as sb  # noqa: E402
import webcam_node as wc    # noqa: E402

INC = 2 * math.pi / 360


def hits(ranges):
    """{angle in whole degrees: range} of the bins with a return (360 bins)."""
    return {i - 180: r for i, r in enumerate(ranges) if math.isfinite(r)}


def test_parse_lines():
    assert sb.parse_line('SCAN,7,6.05\r') == sb.ScanStart(7, 6.05)
    assert sb.parse_line('P,7,341.4,1118,40') == sb.Point(7, 341.4, 1118.0, 40)
    assert sb.parse_line('P,7,341.44,1118.0,40,123456').dist_mm == 1118.0
    assert sb.parse_line('HELLO_ACK,1,ESP32_SENSOR,1') == 'HELLO_ACK'


@pytest.mark.parametrize('line', [
    '', ',', 'garbage', 'P', 'P,1,2', 'P,7,341.4,11', 'P,x,1,2,3', 'P,7,nan,100,4', 'P,7,10,inf,4', 'P,7,400,100,4',
    'P,7,10,-5,4', 'SCAN,1', 'SCAN,a,b', 'IMU,1,2,3', 'IMU,1,0,0,0,0,3,3,3,3', 'IMU,1,nan,0,0,0,3,3,3,3',
    '\x00\ufffd\ufffdP,1', 'STAT,1,2,3,4,5,6', 'P,1,2,3,4P,1,2,3,4'])
def test_garbage_lines(line):
    assert sb.parse_line(line) is None


def test_line_buffer_split_and_noise():
    buf = sb.LineBuffer(limit=32)
    assert buf.feed(b'SCAN,1,') == []
    assert buf.feed(b'6.0\r\n\xff\xfe\nP,') [0] == 'SCAN,1,6.0'
    buf.feed(b'x' * 100)
    assert buf.feed(b'\nHELLO_ACK,1\n')[-1] == 'HELLO_ACK,1'


def test_known_object_front_left():
    """Robot frame: x forward, y left. An object 1.0 m ahead and 0.5 m left of the LiDAR: bearing +26.565 deg,
    1.118 m. The sensor counts clockwise and its zero is 8 deg CCW of the front, so it reports 8 - 26.565 = 341.435."""
    ranges = sb.scan_ranges([(341.435, 1118.0)])
    assert len(ranges) == 360
    assert hits(ranges) == {27: pytest.approx(1.118)}
    a = -math.pi + INC * (27 + 180)
    x, y = 1.118 * math.cos(a), 1.118 * math.sin(a)
    assert x == pytest.approx(1.0, abs=0.01) and y == pytest.approx(0.5, abs=0.01)


def test_mirror_and_yaw():
    assert math.degrees(sb.robot_angle(90, True, 0)) == pytest.approx(-90)
    assert math.degrees(sb.robot_angle(90, False, 0)) == pytest.approx(90)
    assert math.degrees(sb.robot_angle(0, True, 8)) == pytest.approx(8)
    assert math.degrees(sb.robot_angle(200, False, 8)) == pytest.approx(-152)
    assert math.degrees(sb.robot_angle(188, True, 8)) == pytest.approx(-180)


def test_range_limits_and_nearest_per_bin():
    ranges = sb.scan_ranges([(0, 100), (10, 4090), (20, 2000), (20.1, 1500)], mirror=False, yaw_deg=0, sectors=())
    assert hits(ranges) == {20: pytest.approx(1.5)}
    assert all(r == math.inf for i, r in enumerate(ranges) if i != 200)


@pytest.mark.parametrize('bearing, dist_mm, seen', [
    (-8, 210, False), (-11.5, 240, False), (-8, 260, True), (-14, 210, True),
    (173, 180, False), (176.5, 160, False), (173, 210, True), (-179, 180, True)])
def test_self_sectors(bearing, dist_mm, seen):
    raw = (8 - bearing) % 360                 # mirrored, yaw 8
    assert bool(hits(sb.scan_ranges([(raw, dist_mm)]))) == seen


def test_scan_assembly():
    a = sb.ScanAssembler(min_points=2)
    assert a.add(sb.Point(0, 1, 500, 40), 0.0) is None      # partial revolution before the first marker
    assert a.add(sb.ScanStart(1, 6), 1.0) is None
    assert a.add(sb.Point(1, 10, 500, 40), 1.05) is None
    assert a.add(sb.Point(1, 20, 600, 40), 1.10) is None
    scan = a.add(sb.ScanStart(2, 6), 1.17)
    assert scan.points == [(10, 500), (20, 600)]
    assert scan.stamp == 1.0 and scan.scan_time == pytest.approx(0.17)
    a.add(sb.Point(2, 10, 500, 40), 1.2)
    a.add(sb.Point(2, 11, 500, 40), 1.2)
    scan = a.add(sb.Point(3, 12, 500, 40), 1.34)            # SCAN line lost
    assert len(scan.points) == 2 and a.points == [(12, 500)]
    a.add(sb.Point(3, 13, 500, 40), 1.4)
    assert a.add(sb.ScanStart(4, 6), 9.0) is None           # the LiDAR stalled: not one revolution


def imu_line(yaw_deg, gyro_z_deg=90.0, cal=3):
    h = math.radians(yaw_deg) / 2
    return (f'IMU,1000,{math.cos(h):.4f},0.0000,0.0000,{math.sin(h):.4f},0.000,0.000,{gyro_z_deg:.3f},'
            f'0.10,0.00,0.00,0.20,0.00,9.81,0,{cal},1,0')


def test_imu_conversion():
    f = sb.imu_fields(sb.parse_line(imu_line(90)))
    x, y, z, w = f['orientation']
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    assert math.degrees(yaw) == pytest.approx(90, abs=0.01)      # CCW positive
    assert f['angular_velocity'][2] == pytest.approx(math.pi / 2, rel=1e-3)
    assert f['linear_acceleration'] == (0.20, 0.0, 9.81)         # with gravity, not the gravity-free fields
    assert f['orientation_covariance'][8] > f['orientation_covariance'][0] > 0
    uncal = sb.imu_fields(sb.parse_line(imu_line(0, cal=0)))
    assert uncal['orientation_covariance'][8] > f['orientation_covariance'][8]


def test_imu_short_form():
    f = sb.imu_fields(sb.parse_line('IMU,5,1,0,0,0,0,3,0,0'))
    assert f['angular_velocity_covariance'][0] == -1 and f['linear_acceleration_covariance'][0] == -1


def yaw_track(tracker, samples):
    """[(raw yaw deg, board s, host s)] -> the published yaw, deg."""
    out = []
    for yaw, board, host in samples:
        h = math.radians(yaw) / 2
        rec = sb.ImuLine((math.cos(h), 0.0, 0.0, math.sin(h)), None, None, (3, 3, 3, 0), int(board * 1e6) % 2 ** 32)
        w, _, _, z = tracker.fix(rec, host)
        out.append(math.degrees(math.atan2(2 * w * z, 1 - 2 * z * z)))
    return out


def turn(yaw0, rate, seconds, board, host):
    n = int(seconds / 0.02)
    return [((yaw0 + rate * 0.02 * i + 180) % 360 - 180, board + 0.02 * i, host + 0.02 * i) for i in range(n)]


def test_yaw_passes_through_a_normal_turn():
    samples = turn(0, 170, 3.0, 4293.0, 5.0)             # over +-180 deg, and micros() wraps at 4294.97 s
    y = sb.YawTracker()
    assert yaw_track(y, samples) == pytest.approx([s[0] for s in samples], abs=1e-6)
    assert y.offset == 0.0
    # lines held up for 0.8 s and delivered at once
    assert yaw_track(y, [(151, 4296.0, 8.8), (153, 4296.02, 8.8), (155, 4296.04, 8.8)])[-1] == pytest.approx(155)


def test_yaw_continues_after_a_restart():
    y = sb.YawTracker()
    yaw_track(y, turn(0, 90, 1.0, 100.0, 50.0) + [(90, 101.0, 51.0)])
    # the board rebooted: its clock and the BNO055 start again
    assert yaw_track(y, [(0, 1.5, 54.0), (1, 1.52, 54.02)]) == pytest.approx([90, 91])
    # BNO055_LOST ... BNO055_OK: the board clock goes on
    y.restarted()
    assert yaw_track(y, [(-170, 1.54, 54.04), (-171, 1.56, 54.06)]) == pytest.approx([91, 90])
    # silence with nothing else to tell
    assert yaw_track(y, [(0, 11.56, 64.06), (2, 11.58, 64.08)]) == pytest.approx([90, 92])


def test_yaw_impossible_step_and_short_gap():
    y = sb.YawTracker()
    assert yaw_track(y, [(0, 1.0, 1.0), (60, 1.02, 1.02), (61, 1.04, 1.04)]) == pytest.approx([0, 0, 1])
    y = sb.YawTracker()                                  # 0.4 s without lines in a turn: the turn counts
    assert yaw_track(y, [(0, 1.0, 1.0), (25, 1.4, 1.4)]) == pytest.approx([0, 25])


def test_yaw_offset_keeps_roll_and_pitch():
    y = sb.YawTracker()
    c, s = math.cos(0.05), math.sin(0.05)                # pitched 0.1 rad
    y.fix(sb.ImuLine((c, 0.0, s, 0.0), None, None, (3,) * 4, 0), 0.0)
    y.offset = 1.0
    w, x, qy, z = y.fix(sb.ImuLine((c, 0.0, s, 0.0), None, None, (3,) * 4, 20000), 0.02)
    assert math.asin(2 * (w * qy - z * x)) == pytest.approx(0.1)
    assert math.atan2(2 * (w * z + x * qy), 1 - 2 * (qy * qy + z * z)) == pytest.approx(1.0)


def test_resolve_port(tmp_path):
    assert sb.resolve_port('tcp://host:8888') == 'tcp://host:8888'
    assert sb.resolve_port('auto', str(tmp_path)) == '/dev/ttyUSB0'
    (tmp_path / 'usb-Other-port0').touch()
    (tmp_path / 'usb-1a86_USB_Serial-if00-port0').touch()
    assert sb.resolve_port('auto', str(tmp_path)).endswith('usb-1a86_USB_Serial-if00-port0')


def test_camera_search_never_falls_back(tmp_path):
    def add(node, name, index):
        d = tmp_path / node
        d.mkdir()
        (d / 'name').write_text(name + '\n')
        (d / 'index').write_text(f'{index}\n')

    add('video0', 'Integrated Camera: Integrated C', 0)
    assert wc.resolve_device('', 'USB Video', str(tmp_path)) is None
    add('video3', 'USB Video: USB Video', 1)
    add('video2', 'USB Video: USB Video', 0)
    assert wc.resolve_device('', 'USB Video', str(tmp_path)) == '/dev/video2'


def test_camera_info_from_calibration_file():
    cal = wc.load_calibration(wc.DEFAULT_CALIBRATION)
    info = wc.camera_info_fields(cal, 1280, 720)
    assert info['k'][0] == pytest.approx(849.9717, abs=1e-3) and info['k'][4] == pytest.approx(883.9082, abs=1e-3)
    assert info['k'][2] == pytest.approx(644.5828, abs=1e-3) and info['k'][5] == pytest.approx(351.0003, abs=1e-3)
    assert info['d'][0] == pytest.approx(-0.41996, abs=1e-5) and len(info['d']) == 5
    assert info['p'][0] == info['k'][0] and info['distortion_model'] == 'plumb_bob'
    half = wc.camera_info_fields(cal, 640, 360)
    assert half['k'][0] == pytest.approx(info['k'][0] / 2)
    assert wc.camera_info_fields(cal, 640, 480)['k'] == [0.0] * 9
    if wc.rclpy is not None:
        assert wc.CameraInfo(**info).width == 1280
