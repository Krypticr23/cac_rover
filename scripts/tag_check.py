#!/usr/bin/env python3
"""
Does the camera read the start-zone tags, and is the printed size right? Needs only the
camera: no map, no motor board, nothing moves.

    ros2 launch realsense2_camera rs_launch.py rgb_camera.color_profile:=640x480x15
    python3 scripts/tag_check.py                          # family and size from gen_competition
    python3 scripts/tag_check.py --size 0.16              # black square side, m (tape it)
    python3 scripts/tag_check.py --tape 1.50              # one tag, lens to tag centre: checks --size

Prints each tag's ID, distance, size in the image and frames seen. "turned 180" is normal
for official AprilTag prints (upside down next to OpenCV's own); the localizer handles it.
Exit code 0 if a start-zone tag was seen.
"""

import argparse
import os
import sys
import time

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gen_competition as G      # noqa: E402
from marker_localizer import make_detector, tag_px, tag_square, upright      # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--family', default=G.TAG_FAMILY, choices=['aruco', 'apriltag'])
    ap.add_argument('--size', type=float, default=G.TAG_BLACK, help='black square side, m')
    ap.add_argument('--tape', type=float, default=0.0, help='taped distance lens to tag centre, m')
    ap.add_argument('--secs', type=float, default=8.0)
    ap.add_argument('--image', default='/camera/camera/color/image_raw')
    ap.add_argument('--info', default='/camera/camera/color/camera_info')
    a = ap.parse_args()

    import rclpy
    from cv_bridge import CvBridge
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    rclpy.init()
    n = rclpy.create_node('tag_check')
    br, detect = CvBridge(), make_detector(a.family)
    st = {'K': None, 'D': None, 'frames': 0}
    seen = {}

    def on_info(m):
        if m.k[0] > 0:
            st['K'] = np.array(m.k, dtype=float).reshape(3, 3)
            st['D'] = np.array(m.d, dtype=float) if len(m.d) else np.zeros(5)

    def on_image(m):
        if st['K'] is None:
            return
        st['frames'] += 1
        corners, ids, _ = detect(br.imgmsg_to_cv2(m, 'mono8'))
        for c, i in zip(corners, [] if ids is None else ids.flatten()):
            q, roll = upright(c)
            ok, _, t = cv2.solvePnP(tag_square(a.size), q.astype(np.float64), st['K'], st['D'],
                                    flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                seen.setdefault(int(i), []).append((float(np.linalg.norm(t)), tag_px(q), roll))

    n.create_subscription(CameraInfo, a.info, on_info, 10)
    n.create_subscription(Image, a.image, on_image, qos_profile_sensor_data)
    print(f'looking for {a.family} tags, black square {a.size:.4f} m, for {a.secs:.0f} s on {a.image}')
    end = time.monotonic() + a.secs
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node()
    rclpy.shutdown()

    if not st['frames']:
        sys.exit('no images (or no camera_info): is the camera node running?')
    known = {m[0] for m in G.MARKERS}
    for i, v in sorted(seen.items()):
        r, px, roll = (float(np.median([x[k] for x in v])) for k in range(3))
        print(f'tag {i}: {r:.3f} m from the lens, {px:.0f} px, {len(v)}/{st["frames"]} frames'
              + (f', turned {roll * 90:.0f}' if roll else '') + ('' if i in known else '  (NOT a start-zone ID)'))
        if a.tape > 0:
            print(f'       taped {a.tape:.3f} m -> tag size {a.size * a.tape / r:.4f} m (used {a.size:.4f})')
    if not known & set(seen):
        sys.exit(f'no start-zone tag {sorted(known)} in {st["frames"]} frames: check the family, the light and '
                 'the white border')


if __name__ == '__main__':
    main()
