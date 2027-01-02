"""Scoop fix mode: the wrist follows a goal and the scoop link keeps its angle from the horizontal."""
import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import arm_kinematics as K   # noqa: E402

CFG = K.load_config()


def follow(pose, goal, angle, max_joint=2.7):
    path = [list(pose)]
    for _ in range(3000):
        step = K.level_step(CFG, path[-1], goal, angle, max_joint)
        if step is None:
            break
        path.append(step)
    return path


def test_scoop_angle_and_limits_hold_along_every_move():
    rnd = random.Random(5)
    for _ in range(150):
        pose = [135.0] + [rnd.uniform(CFG['min_deg'][i], CFG['max_deg'][i]) for i in (1, 2, 3)]
        angle = K.wrap_deg(K.link_angles(CFG, pose)[2])
        path = follow(pose, (rnd.uniform(-45, 45), rnd.uniform(-45, 45)), angle)
        assert len(path) < 3000
        for a, b in zip(path, path[1:]):
            assert abs(K.wrap_deg(K.link_angles(CFG, b)[2] - angle)) < 0.5
            assert max(abs(b[i] - a[i]) for i in range(4)) <= 2.7 + 1e-6
            assert all(CFG['min_deg'][i] - 1e-6 <= b[i] <= CFG['max_deg'][i] + 1e-6 for i in range(4))


def test_reaches_a_goal_starting_from_the_stretched_home_pose():
    path = follow(CFG['home_deg'], (30.0, 10.0), 0.0)
    assert K.joint_points(CFG, path[-1])[2] == pytest.approx((30.0, 10.0), abs=0.2)
    assert K.link_angles(CFG, path[-1])[2] == pytest.approx(0.0, abs=0.5)


def test_turning_the_scoop_keeps_the_wrist_in_place():
    pose = follow(CFG['home_deg'], (30.0, 10.0), 0.0)[-1]
    got = follow(pose, K.joint_points(CFG, pose)[2], -45.0)[-1]
    assert K.link_angles(CFG, got)[2] == pytest.approx(-45.0, abs=0.5)
    assert math.dist(K.joint_points(CFG, got)[2], K.joint_points(CFG, pose)[2]) < 0.3


def test_gui_drag_in_scoop_fix_mode(tmp_path):
    tk = pytest.importorskip('tkinter')
    import argparse
    import time
    import arm_gui as G
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('no display')
    root.withdraw()
    args = argparse.Namespace(demo=True, locked=False, port=None, config=None, csv=None)
    ctl = G.build_controller(args, CFG)
    win = G.ArmWindow(root, ctl, CFG, str(tmp_path / 'm.csv'))
    try:
        win.mode_var.set('level')
        win._mode_changed()
        x, y = win._px(*K.joint_points(CFG, win.pose)[2])
        win._side_press(argparse.Namespace(x=x, y=y))
        win._side_drag(argparse.Namespace(x=x - 12 * win.px_per_cm, y=y - 8 * win.px_per_cm))
        end = time.time() + 6
        while time.time() < end:
            root.update()
            time.sleep(0.01)
        assert K.joint_points(CFG, win.pose)[2] == pytest.approx((29.0, 8.0), abs=0.5)
        assert K.link_angles(CFG, win.pose)[2] == pytest.approx(0.0, abs=0.5)
        win._side_release(None)
        assert win.level_goal is None
    finally:
        root.destroy()
