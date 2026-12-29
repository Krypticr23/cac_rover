"""calibrate_camera.py on synthetic views."""
import math
import os
import sys

import cv2
import numpy as np
import pytest

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path[:0] = [os.path.join(HERE, '..', 'scripts'), os.path.join(HERE, '..', '..', 'scripts')]
import calibrate_camera as cc  # noqa: E402

K = np.array([[700.0, 0, 640], [0, 700.0, 360], [0, 0, 1]])


def square(x, y, yaw, half=0.09, z=0.12):
    n = np.array([math.cos(yaw), math.sin(yaw), 0])
    right, up, c = np.array([-n[1], n[0], 0]), np.array([0, 0, 1.0]), np.array([x, y, z])
    return np.array([c + half * (a * right + b * up) for a, b in ((-1, 1), (1, 1), (1, -1), (-1, -1))])


TAGS = {0: square(0.05, 0.25, 0), 1: square(0.047, 0.946, 0), 2: square(0.591, -0.094, math.pi / 2)}


def rot(axis, a):
    return cv2.Rodrigues(np.array(axis, dtype=float) * a)[0]


@pytest.mark.parametrize('turn', [0, 2])
def test_recovers_mount_and_tag_turns(turn):
    roll, pitch, pos = math.radians(9), math.radians(-6), np.array([1.1, 0.45, 0.11])
    link = rot((0, 0, 1), math.radians(185)) @ rot((0, 1, 0), pitch) @ rot((1, 0, 0), roll)
    R = (link @ cc.R_LINK_OPTICAL).T
    rvec, t = cv2.Rodrigues(R)[0], -R @ pos
    # a turned tag: the detector's corner k lies at the physical corner k + turn
    seen = {i: cv2.projectPoints(np.roll(q, -turn, axis=0), rvec, t, K, None)[0].reshape(4, 2)
            for i, q in TAGS.items()}
    r = cc.solve(seen, TAGS, K, np.zeros(5))
    assert r['tag_turns'] == {0: turn, 1: turn, 2: turn}
    assert r['roll_deg'] == pytest.approx(9, abs=0.1) and r['pitch_deg'] == pytest.approx(-6, abs=0.1)
    assert r['height'] == pytest.approx(0.11, abs=0.002) and not cc.problems(r)


def test_known_camera_height_moves_the_tags():
    r = cc.known_height({'height': 0.059}, 0.17, 0.12)
    assert r['height'] == 0.17 and r['tag_centre_z'] == pytest.approx(0.231)
