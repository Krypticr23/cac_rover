#!/usr/bin/env python3
"""
Detect AprilTags in the RealSense colour image and get positions from them. Needs
only the camera: no SLAM, no wheels. (marker_localizer.py is the node that anchors the
SLAM map to the arena for the mission; this one is for direct tag positions and checks.)

    python3 scripts/tag_detector.py                      # tag36h11, the 0.25 m plate
    python3 scripts/tag_detector.py --ros-args -p tag_size:=0.10 -p family:=aruco

tag_size is the side of the BLACK square, not of the paper: every distance scales with it.

    /tags/detections   std_msgs/String JSON, one per processed frame (tags may be []):
        tags[]: id, position [x right, y down, z forward] m in the camera optical frame,
                distance (straight line), bearing_deg (+ = left), facing_deg (0 = seen
                square on), reproj_px, ambiguous (facing_deg could be the mirrored
                solution; the position is still usable), and base [x forward, y left,
                z up] m when TF has base_frame -> camera
        arena:  where the rover is, from the tags whose place is known
                (gen_competition.MARKERS, CAC_TAG_LAYOUT / CAC_TAG_TOP), else null
                (also null when the only one is ambiguous: far away or seen square on):
                frame (base_frame, or the camera's without that TF), x, y, z, yaw_deg, tags
    /tags/debug_image  the image with the tags drawn (only while someone subscribes)
    TF                 camera optical frame -> tag_<id>
"""

import json
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_competition as G      # noqa: E402
import gen_markers as GM         # noqa: E402
from marker_localizer import MarkerLocalizer, mat_of_tf, quat_of_mat, tag_corners_arena  # noqa: E402

CAM = '/camera/camera/color'
AMBIGUOUS_RATIO = 2.0       # the 2nd IPPE solution's error under this x the best one's


def make_detector(family):
    """gray image -> [(id, corners 4x2)], corners refined to sub-pixel.

    The refinement window must stay smaller than the tag's cells, or it locks onto the
    pattern inside: with rendered 0.184 m tags at 3.5-4.5 m a fixed 5 px window had a
    95th percentile position error of 14 %, 3 px 1.7 %; closer than 2.5 m 5 px is better."""
    d = cv2.aruco.getPredefinedDictionary(GM.FAMILIES[family])
    cells = d.markerSize + 2                        # with the black border
    if hasattr(cv2.aruco, 'ArucoDetector'):         # OpenCV 4.7 renamed the API
        find = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers
    else:
        prm = cv2.aruco.DetectorParameters_create()
        find = lambda img: cv2.aruco.detectMarkers(img, d, parameters=prm)      # noqa: E731
    stop = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)

    def detect(gray):
        corners, ids, _ = find(gray)
        out = []
        for c, i in zip(corners, [] if ids is None else ids.ravel()):
            c = c.reshape(4, 2).astype(np.float32)
            edge = min(np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1))
            win = 5 if edge / cells > 5.5 else 3
            out.append((int(i), cv2.cornerSubPix(gray, c.reshape(-1, 1, 2), (win, win), (-1, -1), stop).reshape(4, 2)))
        return out
    return detect


def square(side):
    """The tag's corners in its own frame (x right, y up, z out of the face), OpenCV's order."""
    h = side / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)


def solve_tag(corners, side, K, D):
    """(T_cam_tag 4x4, reprojection error px, ambiguous) of one tag, or None."""
    n, rvecs, tvecs, errs = cv2.solvePnPGeneric(square(side), corners.reshape(4, 2).astype(np.float64),
                                                K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not n:
        return None
    errs = np.asarray(errs).ravel()                 # best first
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvecs[0])[0]
    T[:3, 3] = np.asarray(tvecs[0]).ravel()
    ambiguous = n > 1 and errs[1] < AMBIGUOUS_RATIO * max(errs[0], 0.05)
    return T, float(errs[0]), bool(ambiguous)


def solve_arena(found, known, side, K, D):
    """T_arena_cam from {id: (corners, T_cam_tag)} and {id: arena corners}; None if no known tag."""
    ids = [i for i in found if i in known]
    if not ids:
        return None, []
    if len(ids) == 1:
        T_ct = found[ids[0]][1]
        in_cam = (T_ct[:3, :3] @ square(side).T).T + T_ct[:3, 3]
        return MarkerLocalizer.rigid(in_cam, known[ids[0]]), ids
    obj = np.concatenate([known[i] for i in ids]).astype(np.float64)
    img = np.concatenate([found[i][0].reshape(4, 2) for i in ids]).astype(np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None, []
    _, rvec, tvec = cv2.solvePnP(obj, img, K, D, rvec, tvec, True, flags=cv2.SOLVEPNP_ITERATIVE)
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = tvec.ravel()
    return np.linalg.inv(T), ids


class TagDetector(Node):
    def __init__(self):
        super().__init__('tag_detector')
        p = lambda n, v: self.declare_parameter(n, v).value     # noqa: E731
        image, info = p('image_topic', f'{CAM}/image_raw'), p('camera_info_topic', f'{CAM}/camera_info')
        family = p('family', 'apriltag')
        self.side = p('tag_size', G.MARKER_SIDE / (1 + 2 * GM.BORDER_FRACTION))
        self.base = p('base_frame', 'base_footprint')
        self.period = 1.0 / max(p('max_rate', 10.0), 0.1)
        if family not in GM.FAMILIES:
            raise ValueError(f'family must be one of {sorted(GM.FAMILIES)}, not {family!r}')
        self.detect = make_detector(family)
        centre_z = G.MARKER_TOP - G.MARKER_SIDE / 2
        self.known = {i: tag_corners_arena(x, y, yaw, self.side, centre_z) for i, x, y, yaw in G.MARKERS}
        self.K = self.D = None
        self.last_t = self.last_log = 0.0
        self.bridge = CvBridge()
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.tf_pub = TransformBroadcaster(self)
        self.pub = self.create_publisher(String, '/tags/detections', 10)
        self.debug_pub = self.create_publisher(Image, '/tags/debug_image', 1)
        self.create_subscription(CameraInfo, info, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, image, self.on_image, qos_profile_sensor_data)
        self.get_logger().info(f'{family}, black side {self.side:.4f} m, {image}')

    def on_info(self, m):
        if m.k[0] > 0:
            self.K = np.array(m.k, dtype=float).reshape(3, 3)
            self.D = np.array(m.d, dtype=float) if len(m.d) else np.zeros(5)

    def base_from_cam(self, frame):
        try:
            return mat_of_tf(self.tf_buf.lookup_transform(self.base, frame, Time()).transform)
        except TransformException:
            return None

    def on_image(self, msg):
        now = time.monotonic()
        if self.K is None or now - self.last_t < self.period:
            return
        self.last_t = now
        seen = self.detect(self.bridge.imgmsg_to_cv2(msg, 'mono8'))
        frame = msg.header.frame_id
        T_base_cam = self.base_from_cam(frame)
        found, tags, tfs = {}, [], []
        for i, c in seen:
            solved = solve_tag(c, self.side, self.K, self.D)
            if solved is None:
                continue
            T, err, ambiguous = solved
            found[i] = (c, T)
            x, y, z = (float(v) for v in T[:3, 3])
            dist = float(np.linalg.norm(T[:3, 3]))
            facing = math.acos(max(-1.0, min(1.0, float(-T[:3, 2] @ T[:3, 3]) / dist)))
            tag = {'id': i, 'position': [round(v, 4) for v in (x, y, z)], 'distance': round(dist, 4),
                   'bearing_deg': round(math.degrees(math.atan2(-x, z)), 2),
                   'facing_deg': round(math.degrees(facing), 1),
                   'reproj_px': round(err, 3), 'ambiguous': ambiguous}
            if T_base_cam is not None:
                tag['base'] = [round(float(v), 4) for v in (T_base_cam @ T)[:3, 3]]
            tags.append(tag)
            t = TransformStamped()
            t.header, t.child_frame_id = msg.header, f'tag_{i}'
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = x, y, z
            r = t.transform.rotation
            r.x, r.y, r.z, r.w = (float(v) for v in quat_of_mat(T[:3, :3]))
            tfs.append(t)
        if tfs:
            self.tf_pub.sendTransform(tfs)

        arena = None
        # one ambiguous tag cannot place the rover: the mirrored solution is up to metres off
        lone = [t for t in tags if t['id'] in self.known]
        T_ac, used = (None, []) if len(lone) == 1 and lone[0]['ambiguous'] else solve_arena(
            found, self.known, self.side, self.K, self.D)
        if T_ac is not None:
            # heading: the base's x axis, or the optical axis (z) without the base's TF
            if T_base_cam is None:
                T, fwd = T_ac, T_ac[:3, 2]
            else:
                T = T_ac @ np.linalg.inv(T_base_cam)
                fwd = T[:3, 0]
            arena = {'frame': frame if T_base_cam is None else self.base,
                     **{k: round(float(v), 3) for k, v in zip('xyz', T[:3, 3])},
                     'yaw_deg': round(math.degrees(math.atan2(fwd[1], fwd[0])), 1), 'tags': used}
        stamp = msg.header.stamp
        self.pub.publish(String(data=json.dumps({'stamp': stamp.sec + stamp.nanosec * 1e-9, 'frame': frame,
                                                 'tags': tags, 'arena': arena})))
        if tags and now - self.last_log > 1.0:
            self.last_log = now
            s = '; '.join(f'tag {t["id"]}: {t["distance"]:.3f} m, {t["bearing_deg"]:+.1f} deg, '
                          f'xyz {t["position"]}' for t in tags)
            if arena:
                s += f' | arena ({arena["x"]}, {arena["y"]}) yaw {arena["yaw_deg"]} [{arena["frame"]}]'
            self.get_logger().info(s)
        if self.debug_pub.get_subscription_count():
            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8').copy()
            if seen:
                cv2.aruco.drawDetectedMarkers(img, [c.reshape(1, 4, 2) for _, c in seen],
                                              np.array([[i] for i, _ in seen], dtype=np.int32))
            for row, t in enumerate(tags):
                cv2.putText(img, f'{t["id"]}: {t["distance"]:.2f} m {t["bearing_deg"]:+.0f} deg',
                            (10, 24 + 22 * row), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
            out.header = msg.header
            self.debug_pub.publish(out)


def main():
    rclpy.init()
    n = TagDetector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
