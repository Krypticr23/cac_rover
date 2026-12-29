#!/usr/bin/env python3
"""One-shot mount calibration: from one view with ALL the tags, find how each tag is turned and how the
camera is rolled, pitched and high. Writes testbot/config/camera_mount.yaml.

    python3 testbot/scripts/calibrate_camera.py        # stop the launch first: it needs the camera
    cd ~/ws && colcon build --packages-select cac_rover

The bot stands still on a level floor, anywhere it sees every tag. The camera's yaw on the bot cannot be
seen from one place and is taken as zero. Assumes the camera is rolled less than 45 deg."""
import argparse
import math
import os
import sys
import time

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', '..', 'scripts')]
import webcam_node as wc  # noqa: E402

OUT = os.path.join(HERE, '..', 'config', 'camera_mount.yaml')
# camera_link (x ahead, y left, z up) -> optical (x right, y down, z ahead)
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def detect(gray):
    """{id: 4x2 corners}"""
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        corners, ids, _ = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=cv2.aruco.DetectorParameters_create())
    return {} if ids is None else {int(i): c.reshape(4, 2) for c, i in zip(corners, ids.ravel())}


def quarter_turns(corners):
    """Quarter turns (clockwise in the image) of a tag from upright: 0..3."""
    dx, dy = corners[1] - corners[0]
    return int(round(math.atan2(dy, dx) / (math.pi / 2))) % 4


def solve(seen, tags, K, D):
    """seen {id: corners}, tags {id: 4x3 arena corners, upright order} -> mount and fit quality."""
    ids = sorted(set(seen) & set(tags))
    turns = {i: quarter_turns(seen[i]) for i in ids}
    obj = np.concatenate([np.roll(tags[i], -turns[i], axis=0) for i in ids]).astype(np.float64)
    img = np.concatenate([seen[i] for i in ids]).astype(np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, flags=cv2.SOLVEPNP_SQPNP)
    if ok:
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, D, rvec, tvec, True, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError('no pose from these corners')
    R = cv2.Rodrigues(rvec)[0]                              # arena -> optical
    pos = (-R.T @ tvec).ravel()
    link = R.T @ R_LINK_OPTICAL.T                           # camera_link in the arena
    rms = float(np.sqrt(np.mean(np.sum((cv2.projectPoints(obj, rvec, tvec, K, D)[0].reshape(-1, 2) - img) ** 2, 1))))
    return {'roll_deg': math.degrees(math.atan2(link[2, 1], link[2, 2])),
            'pitch_deg': math.degrees(-math.asin(max(-1.0, min(1.0, link[2, 0])))),
            'height': float(pos[2]), 'tag_turns': turns, 'rms_px': rms,
            'camera_xy': [float(pos[0]), float(pos[1])],
            'heading_deg': math.degrees(math.atan2(link[1, 0], link[0, 0]))}


def known_height(r, camera_height, tag_z):
    """One view cannot tell a high camera from low tags: with the camera's height measured, solve the tags'."""
    return {**r, 'height': camera_height, 'tag_centre_z': tag_z + camera_height - r['height']}


def problems(r):
    out = []
    if r['rms_px'] > 10.0:
        out.append(f'fit error {r["rms_px"]:.1f} px: a tag is not where config/arena_testbot.yaml says')
    if abs(r['roll_deg']) > 45 or abs(r['pitch_deg']) > 45:
        out.append('camera tilted more than 45 deg: check the mount and the tag positions')
    if not 0.02 < r['height'] < 0.35:
        out.append(f'camera height {r["height"]:.2f} m is not plausible: check the tag heights (0.12 m centre)')
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--camera-height', type=float, help='m, lens above the floor, measured: then the tag height is solved')
    args = ap.parse_args()
    import testbot_arena as ta
    from marker_localizer import tag_corners_arena
    tags = {i: tag_corners_arena(x, y, yaw, ta.TAG_BLACK, ta.TAG_CENTRE_Z, face_off=0.0)
            for i, x, y, yaw in ta.MARKERS}
    path = wc.find_camera('USB Video')
    if not path:
        raise SystemExit('camera "USB Video" not found')
    cap = cv2.VideoCapture(path, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    views, frame, most, end = {}, None, set(), time.monotonic() + 20
    good = 0
    while good < 20 and time.monotonic() < end:
        ok, f = cap.read()
        if not ok:
            continue
        frame = f
        found = detect(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
        most |= set(found) & set(tags)
        if set(tags) <= set(found):
            good += 1
            for i in tags:
                views.setdefault(i, []).append(found[i])
    cap.release()
    if frame is None:
        raise SystemExit(f'{path} delivered no frames: replug the camera receiver')
    cv2.imwrite('/tmp/testbot_calibration.jpg', frame)
    if good < 5:
        raise SystemExit(f'need all tags {sorted(tags)} in one view; seen: {sorted(most)}, together in {good} frames. '
                         'Move the bot back or turn it. Last frame: /tmp/testbot_calibration.jpg')
    cal = wc.load_calibration(os.path.join(HERE, '..', 'config', 'camera_calibration.yaml'))
    info = wc.camera_info_fields(cal, frame.shape[1], frame.shape[0])
    r = solve({i: np.median(v, axis=0) for i, v in views.items()}, tags,
              np.array(info['k']).reshape(3, 3), np.array(info['d']))
    if args.camera_height:
        r = known_height(r, args.camera_height, ta.TAG_CENTRE_Z)
        print(f'camera height given as {r["height"]:.3f} m: the tag centres are {r["tag_centre_z"]:.3f} m up')
    print(f'roll {r["roll_deg"]:.1f} deg, pitch {r["pitch_deg"]:.1f} deg (+ = down), height {r["height"]:.3f} m, '
          f'fit {r["rms_px"]:.1f} px\ntag quarter turns {r["tag_turns"]} (2 = upside down)\n'
          f'camera at arena {r["camera_xy"][0]:.2f}, {r["camera_xy"][1]:.2f}, heading {r["heading_deg"]:.0f} deg')
    bad = problems(r)
    if bad:
        raise SystemExit('NOT saved: ' + '; '.join(bad))
    with open(OUT, 'w') as f:
        yaml.safe_dump({'roll_deg': round(r['roll_deg'], 2), 'pitch_deg': round(r['pitch_deg'], 2),
                        'height': round(r['height'], 3), 'tag_turns': r['tag_turns'],
                        **({'tag_centre_z': round(r['tag_centre_z'], 3)} if 'tag_centre_z' in r else {})}, f)
    print(f'saved {os.path.normpath(OUT)}; now: cd ~/ws && colcon build --packages-select cac_rover')


if __name__ == '__main__':
    main()
