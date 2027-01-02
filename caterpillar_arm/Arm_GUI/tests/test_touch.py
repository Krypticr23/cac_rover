"""Touch mode: inverse kinematics, finger roles, and the GUI driven headlessly (no touch screen needed)."""
import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import arm_kinematics as K   # noqa: E402
import arm_touch as TT       # noqa: E402

CFG = K.load_config()


def reachable_pose(rnd):
    return [135.0] + [rnd.uniform(CFG['min_deg'][i], CFG['max_deg'][i]) for i in (1, 2, 3)]


def test_wrist_ik_hits_any_pose_the_arm_can_make():
    rnd = random.Random(3)
    for _ in range(200):
        start, goal = reachable_pose(rnd), reachable_pose(rnd)
        target = K.joint_points(CFG, goal)[2]
        got = K.solve_wrist(CFG, start, target, K.link_angles(CFG, goal)[2])
        wx, wy = K.joint_points(CFG, got)[2]
        assert math.hypot(wx - target[0], wy - target[1]) < 0.05
        for i in (1, 2, 3):
            assert CFG['min_deg'][i] - 1e-6 <= got[i] <= CFG['max_deg'][i] + 1e-6


def test_wrist_ik_keeps_scoop_direction_and_yaw():
    pose = [100.0, 120.0, 190.0, 140.0]
    before = K.link_angles(CFG, pose)[2]
    got = K.solve_wrist(CFG, pose, (K.joint_points(CFG, pose)[2][0] - 4, K.joint_points(CFG, pose)[2][1] + 3))
    assert got[0] == 100.0
    assert K.link_angles(CFG, got)[2] == pytest.approx(before, abs=0.5)


def test_out_of_reach_target_is_pulled_to_the_nearest_reachable_point():
    got = K.solve_wrist(CFG, CFG['home_deg'], (200.0, 0.0))
    wx, wy = K.joint_points(CFG, got)[2]
    assert wx == pytest.approx(sum(CFG['link_lengths_cm'][:2]), abs=0.5) and abs(wy) < 0.5


def test_aim_scoop_points_at_the_finger():
    pose = list(CFG['home_deg'])
    wx, wy = K.joint_points(CFG, pose)[2]
    got = K.apply_touch(CFG, pose, None, (wx + 5.0, wy + 5.0))
    assert K.link_angles(CFG, got)[2] == pytest.approx(45.0, abs=1.0)


def test_roles_left_finger_places_right_finger_aims():
    r = TT.TouchRoles()
    pos, ang = r.update({7: (300, 100), 9: (100, 120)})           # both land together
    assert pos == (100, 120) and ang == (300, 100)
    pos, ang = r.update({7: (310, 105), 9: (110, 125)})           # ids keep their roles while they move
    assert pos == (110, 125) and ang == (310, 105)
    pos, ang = r.update({7: (320, 105)})                          # the left finger lifts: the scoop finger stays
    assert pos is None and ang == (320, 105)


def test_roles_second_finger_to_the_left_swaps():
    r = TT.TouchRoles()
    r.update({1: (300, 100)})
    pos, ang = r.update({1: (300, 100), 2: (100, 100)})
    assert pos == (100, 100) and ang == (300, 100)


def test_one_finger_places_the_wrist():
    r = TT.TouchRoles()
    assert r.update({4: (50, 60)}) == ((50, 60), None)
    assert r.update({}) == (None, None)


def test_gui_touch_mode_records_an_instant_on_stop(tmp_path):
    pytest.importorskip('tkinter')
    import argparse
    import arm_gui as G
    import tkinter as tk
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('no display')
    root.withdraw()
    cfg = K.load_config()
    args = argparse.Namespace(demo=True, locked=False, port=None, config=None, csv=None)
    ctl = G.build_controller(args, cfg)
    win = G.ArmWindow(root, ctl, cfg, str(tmp_path / 'm.csv'))
    try:
        win.mode_var.set('touch')
        win._mode_changed()
        assert win.mode == 'touch'
        n0 = len(win.instants)
        win.touch_start()
        px = lambda x, y: (G.ORIGIN_X + x * win.px_per_cm, G.ORIGIN_Y - y * win.px_per_cm)   # noqa: E731
        win._touch_update({1: px(30, 10), 2: px(45, 25)})
        wx, wy = K.joint_points(cfg, win.pose)[2]
        assert (wx, wy) == pytest.approx((30, 10), abs=0.5)
        assert K.link_angles(cfg, win.pose)[2] == pytest.approx(math.degrees(math.atan2(15, 15)), abs=1.5)
        win.root.update()
        win.rec_t0 -= 1.5                                     # pretend 1.5 s went by
        win.touch_stop()
        assert len(win.instants) == n0 + 1 and win.rec_t0 is None
        inst = win.instants[-1]
        assert inst.time_s == pytest.approx(1.5, abs=0.3) and inst.stamp
        assert inst.angles == tuple(round(a, 1) for a in win.pose)
        win.mode_var.set('sliders')                           # back to the original GUI: the same history is there
        win._mode_changed()
        assert win.mode == 'sliders' and len(win.instants) == n0 + 1
    finally:
        root.destroy()
