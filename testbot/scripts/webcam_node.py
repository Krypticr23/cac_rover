#!/usr/bin/env python3
"""The test bot's FPV camera ("USB Video" receiver) -> /camera/image_raw and /camera/camera_info.

Only the named camera (or the device given) is opened: never another camera in its place."""
import glob
import os
import re
import threading
import time

import yaml

try:
    import rclpy
    from rcl_interfaces.msg import ParameterDescriptor
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image
except ImportError:                      # the helper functions work without ROS
    rclpy = None
    Node = object

DEFAULT_CALIBRATION = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'camera_calibration.yaml')
FRAME_ID = 'camera_optical_frame'


def find_camera(name, sysfs='/sys/class/video4linux'):
    """/dev/videoN of the capture node (index 0) whose V4L2 name contains `name`, or None."""
    found = []
    for d in glob.glob(os.path.join(sysfs, 'video*')):
        m = re.fullmatch(r'video(\d+)', os.path.basename(d))
        try:
            with open(os.path.join(d, 'name')) as f:
                card = f.read().strip()
            with open(os.path.join(d, 'index')) as f:
                index = int(f.read())
        except (OSError, ValueError):
            continue
        if m and index == 0 and name in card:
            found.append(int(m.group(1)))
    return f'/dev/video{min(found)}' if found else None


def resolve_device(device, name, sysfs='/sys/class/video4linux'):
    """device '' or 'auto' -> search by name; a number N -> /dev/videoN; else a path. None = not there."""
    device = str(device).strip()
    if device in ('', 'auto'):
        return find_camera(name, sysfs)
    path = f'/dev/video{int(device)}' if device.isdigit() else device
    return path if os.path.exists(path) else None


def load_calibration(path):
    with open(path) as f:
        c = yaml.safe_load(f)
    return dict(fx=float(c['fx']), fy=float(c['fy']), cx=float(c['cx']), cy=float(c['cy']),
                dist=[float(v) for v in c['dist']], width=int(c['width']), height=int(c['height']))


def camera_info_fields(cal, width, height):
    """CameraInfo contents for images of width x height. Same shape as the calibration: scaled. Another shape: all zero
    (= uncalibrated), because it is unknown how the camera cropped."""
    sx, sy = width / cal['width'], height / cal['height']
    if abs(sx - sy) > 0.01:
        return dict(width=width, height=height, distortion_model='', d=[], k=[0.0] * 9, r=[0.0] * 9, p=[0.0] * 12)
    fx, fy, cx, cy = cal['fx'] * sx, cal['fy'] * sy, cal['cx'] * sx, cal['cy'] * sy
    return dict(width=width, height=height, distortion_model='plumb_bob', d=list(cal['dist']),
                k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0])


class WebcamNode(Node):
    STALL_S = 3.0

    def __init__(self):
        super().__init__('webcam_node')
        from cv_bridge import CvBridge
        any_type = ParameterDescriptor(dynamic_typing=True)          # device:=2 and fps:=15 or 15.0

        def param(name, default):
            return self.declare_parameter(name, default, any_type).value

        self.device = str(param('device', ''))
        self.camera_name = str(param('camera_name', 'USB Video'))
        self.width = int(param('width', 1280))
        self.height = int(param('height', 720))
        self.fps = float(param('fps', 15))
        path = str(param('calibration_file', DEFAULT_CALIBRATION)) or DEFAULT_CALIBRATION
        self.calibration = load_calibration(path)                    # a missing file is an error at start
        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, '/camera/image_raw', 1)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/camera_info', 1)
        self.size_warned = None
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        import cv2
        said = None
        while not self.stop.is_set():
            path = resolve_device(self.device, self.camera_name)
            problem = None
            if path is None:
                what = f'device {self.device}' if self.device not in ('', 'auto') else f'camera "{self.camera_name}"'
                problem = f'{what} not found; retrying'
            else:
                cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
                try:
                    if not cap.isOpened():
                        problem = f'cannot open {path} (busy or no permission?); retrying'
                    else:
                        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                        cap.set(cv2.CAP_PROP_FPS, self.fps)
                        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                        self.get_logger().info(f'camera opened: {path}')
                        said = None
                        if self._capture(cap):
                            problem = f'{path} stopped delivering images; reopening'
                except Exception as e:  # noqa: BLE001
                    problem = f'camera error: {e}; reopening'
                finally:
                    cap.release()
            if problem and problem != said and not self.stop.is_set():
                said = problem
                self.get_logger().warning(problem)
            self.stop.wait(1.0)

    def _capture(self, cap):
        """Publish until stopped (False) or the camera stalls (True)."""
        period = 1.0 / self.fps
        due = 0.0
        last = time.monotonic()
        while not self.stop.is_set():
            ok, frame = cap.read()           # OpenCV's V4L2 read gives up by itself after some seconds
            now = time.monotonic()
            if not ok or frame is None:
                if now - last > self.STALL_S:
                    return True
                self.stop.wait(0.05)
                continue
            last = now
            if now < due - 0.01:
                continue
            due = max(due + period, now)
            self._publish(frame)
        return False

    def _publish(self, frame):
        stamp = self.get_clock().now().to_msg()
        height, width = frame.shape[:2]
        fields = camera_info_fields(self.calibration, width, height)
        if (width, height) != (self.calibration['width'], self.calibration['height']) and self.size_warned != (width, height):
            self.size_warned = (width, height)
            self.get_logger().warning(
                f'camera gives {width}x{height}, calibration is {self.calibration["width"]}x{self.calibration["height"]}: '
                + ('intrinsics scaled' if fields['d'] else 'camera_info is published uncalibrated'))
        image = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        info = CameraInfo(**fields)
        for msg in (image, info):
            msg.header.stamp = stamp
            msg.header.frame_id = FRAME_ID
        self.info_pub.publish(info)
        self.image_pub.publish(image)

    def destroy_node(self):
        self.stop.set()
        self.thread.join(timeout=12.0)
        super().destroy_node()


def main():
    if rclpy is None:
        raise SystemExit('ROS 2 is not sourced')
    rclpy.init()
    node = WebcamNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
