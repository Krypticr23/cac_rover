import os
import sys
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import arm_gate as G                             # noqa: E402
import arm_kinematics as K                       # noqa: E402
from arm_link import ArmController               # noqa: E402
from arm_sim import SimArmBoard, sim_link_kwargs  # noqa: E402
from arm_web import WebArm                       # noqa: E402


@pytest.fixture
def arm(tmp_path):
    cfg = K.load_config()
    ctl = ArmController(cfg, **sim_link_kwargs(SimArmBoard()))
    ctl.start()
    end = time.monotonic() + 3
    while not ctl.connected and time.monotonic() < end:
        time.sleep(0.02)
    assert ctl.connected
    yield WebArm(ctl, cfg, gate_path=str(tmp_path / 'gate.json'),
                 gate_dir=str(tmp_path / 'gate_files'))
    ctl.close()


def test_two_fingers_move_two_joints_in_one_frame(arm):
    before = list(arm.pose)
    arm.update(arm.epoch, {'1': [20, 10], '2': [35, 25]})
    assert arm.pose[1] != before[1] and arm.pose[2] != before[2]
    assert arm.pose[3] == before[3]
    # the child is aimed from where the parent has just moved to
    assert K.angle_for_drag(arm.cfg, arm.pose, 2, [35, 25]) == pytest.approx(arm.pose[2])


def test_stop_ignores_drags_sent_before_it(arm):
    assert arm.enable()[0]
    old = arm.epoch
    arm.stop()
    held = list(arm.pose)
    arm.update(old, {'1': [0, 30]})
    assert arm.pose == held


def test_quiet_page_holds_once(arm):
    assert arm.enable()[0]
    arm.update(arm.epoch)
    assert not arm.check_lost()
    assert arm.check_lost(time.monotonic() + 5)
    assert not arm.check_lost(time.monotonic() + 5)


def test_touch_mode_and_instants_files(arm, tmp_path):
    arm.motions_dir = str(tmp_path)
    arm.command('mode', 'touch')
    before = list(arm.pose)
    arm.update(arm.epoch, touches={'1': [25, 10], '2': [45, 5]})
    assert arm.pose != before
    arm.command('add')
    assert arm.command('save') == 'name'
    assert arm.command('save', name='../a b') is None
    assert (tmp_path / 'a b.csv').exists()
    arm.command('add')
    assert arm.command('open', name='a b.csv') == 'unsaved'
    arm.command('open', name='a b.csv', force=True)
    assert len(arm.instants) == 1 and not arm.dirty


def test_scoop_fix_moves_the_wrist_and_keeps_the_angle(arm):
    arm.command('mode', 'level')
    held = arm.level_deg
    arm.update(arm.epoch, goal=[30, 15])
    t = time.monotonic()
    for n in range(1, 60):
        arm.last_seen = None
        arm.tick(t + n * 0.05)
    assert K.joint_points(arm.cfg, arm.pose)[2][1] > 5
    assert K.link_angles(arm.cfg, arm.pose)[2] == pytest.approx(held, abs=0.5)


def test_play_runs_the_instants(arm):
    assert arm.enable()[0]
    arm.update(arm.epoch, sliders={'1': 120})
    arm.command('time', 0.3)
    arm.command('add')
    assert arm.command('play', force=True) is None
    arm.play_thread.join(timeout=3)
    assert arm.pose[1] == pytest.approx(120)


def test_free_drag_pulls_a_joint_to_the_finger(arm):
    home = arm.cfg['home_deg']
    wrist = K.joint_points(arm.cfg, K.free_drag(arm.cfg, home, {2: (25, 20)}))[2]
    assert wrist == pytest.approx((25, 20), abs=0.1)
    tip = K.joint_points(arm.cfg, K.free_drag(arm.cfg, home, {3: (20, 30)}))[3]
    assert tip == pytest.approx((20, 30), abs=0.5)
    held = K.free_drag(arm.cfg, home, {1: (20, 11), 3: (40, 20)})
    assert held[1] == pytest.approx(K.angle_for_drag(arm.cfg, home, 1, (20, 11)))
    assert K.joint_points(arm.cfg, held)[3] == pytest.approx((40, 20), abs=0.5)
    for pose in (held, K.free_drag(arm.cfg, home, {3: (-90, -90)})):
        assert pose == K.clamp_pose(arm.cfg, pose)


def test_recording_takes_points_and_total_time_can_change(arm):
    arm.command('mode', 'level')
    held = arm.level_deg
    arm.command('rec_start')
    arm.update(arm.epoch, goal=[30, 15])
    t = arm.rec_last
    for n in range(1, 41):                         # 2 s of 50 ms ticks
        arm.last_seen = None
        arm.tick(t + n * 0.05)
    arm.command('rec_stop')
    assert not arm.instants
    arm.command('add')
    assert len(arm.instants) >= 9
    for i in arm.instants:
        assert K.link_angles(arm.cfg, i.angles)[2] == pytest.approx(held, abs=0.5)
    total = sum(i.time_s for i in arm.instants)
    arm.command('total', total / 2)
    assert sum(i.time_s for i in arm.instants) == pytest.approx(total / 2, abs=0.05)
    before = [i.time_s for i in arm.instants]
    arm.command('total', 0.01)
    assert [i.time_s for i in arm.instants] == before


def test_shortening_thins_points_but_keeps_turns(arm):
    import arm_motion as M
    # up to 160 and back, one point a second
    angles = [100, 110, 120, 130, 140, 150, 160, 150, 140, 130]
    arm.instants = [M.Instant((135, a, 200, 135), 1.0) for a in angles]
    arm.command('total', 5)
    assert [i.angles[1] for i in arm.instants] == [100, 160, 130]
    assert sum(i.time_s for i in arm.instants) == pytest.approx(5)
    arm.command('total', 0.1)
    assert arm.instants[-1].angles[1] == 130 and sum(i.time_s for i in arm.instants) == pytest.approx(0.1)


def fill_gate(arm):
    for pos, deg, hold in (('upper', 120, 0.2), ('normal', 90, 0.2), ('lower', 60, 0.2)):
        arm.command('gate_set', {'pos': pos, 'key': 'deg', 'text': str(deg)})
        arm.command('gate_set', {'pos': pos, 'key': 'time_s', 'text': str(hold)})


def test_gate_settings_are_saved_and_pwm_gives_the_angle(arm):
    arm.command('gate_set', {'pos': 'upper', 'key': 'us', 'text': '1500'})
    assert arm.gate_cfg['upper']['deg'] == pytest.approx(90)
    assert G.load(arm.gate_path) == arm.gate_cfg
    arm.command('gate_set', {'pos': 'upper', 'key': 'deg', 'text': '999'})
    assert arm.gate_cfg['upper']['deg'] is None


def test_gate_hold_goes_there_and_back_and_stop_goes_to_normal(arm):
    fill_gate(arm)
    arm.update(arm.epoch, hold='upper')
    assert arm.gate_held is None                  # not enabled
    arm.update(arm.epoch)
    assert arm.enable()[0]
    arm.update(arm.epoch, hold='upper')
    assert arm.gate == 120
    arm.update(arm.epoch)
    assert arm.gate == 90 and arm.gate_held is None
    arm.update(arm.epoch, hold='lower')
    assert arm.check_lost(time.monotonic() + 5)   # page gone quiet while a button is down
    assert arm.gate == 90 and arm.gate_held is None


def test_gate_action_runs_in_order_and_ends_at_normal(arm):
    fill_gate(arm)
    assert arm.enable()[0]
    arm.command('gate_action')
    seen, t = [arm.gate], time.monotonic()
    for n in range(1, 40):
        arm.tick(t + n * 0.02)
        if arm.gate != seen[-1]:
            seen.append(arm.gate)
    assert seen == [120, 90, 60, 90] and arm.gate_action is None


def test_gate_history_files(arm):
    arm.command('gatefile_add')
    assert not arm.history.rows                       # nothing filled in yet
    fill_gate(arm)
    arm.command('gatefile_add')
    assert arm.command('gatefile_save') == 'name'
    assert arm.command('gatefile_save', name='../dig') is None
    assert arm.history.path == arm.history.path_for('dig.csv')
    arm.command('gate_set', {'pos': 'upper', 'key': 'deg', 'text': '150'})
    arm.command('gatefile_add')
    assert arm.command('gatefile_open', name='dig.csv') == 'unsaved'
    arm.command('gatefile_open', name='dig.csv', force=True)
    assert len(arm.history.rows) == 1
    before = arm.gate
    arm.command('gatefile_select', 0)
    assert arm.gate_cfg['upper']['deg'] == 120 and arm.gate == before
    assert arm.command('gatefile_new') == 'name'
    assert arm.command('gatefile_export', name='other') is None
    assert [f[0] for f in arm.state()['gate_file']['files']] == ['dig.csv', 'other.csv']
