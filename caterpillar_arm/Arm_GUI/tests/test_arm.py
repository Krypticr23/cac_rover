import os
import re
import sys
import threading
import time

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
sys.path.insert(0, ROOT)

import arm_kinematics as K      # noqa: E402
import arm_motion as M          # noqa: E402
from arm_link import ArmController, play_motion   # noqa: E402
from arm_sim import SimArmBoard, sim_link_kwargs  # noqa: E402

CFG = K.load_config()


# ---------------------------------------------------------------- config vs firmware

def test_config_matches_the_firmware_tables():
    sketch = open(os.path.join(ROOT, '..', 'Rover_Esp32', 'ESP32_2_Sensors_Servos',
                               'ESP32_2_Sensors_Servos.ino'), encoding='utf-8').read()

    def table(name):
        return [float(v) for v in re.search(r'%s\[5\]\s*=\s*\{([^}]*)\}' % name, sketch).group(1).split(',')][:4]

    assert re.search(r'SERVO_RANGE_DEG\[5\]\s*=\s*\{270, 270, 270, 270, 180\}', sketch)
    assert CFG['min_deg'] == table('MIN_DEG')
    assert CFG['max_deg'] == table('MAX_DEG')
    assert CFG['home_deg'] == table('HOME_DEG')
    assert CFG['link_lengths_cm'] == [23, 18, 12]
    assert CFG['home_deg'] == [135, 135, 200, 135]            # every joint at its centre
    assert (CFG['min_deg'], CFG['max_deg']) == ([45, 16, 30, 40], [225, 180, 260, 250])     # as measured on the arm


# ---------------------------------------------------------------- motion files

def test_csv_roundtrip(tmp_path):
    seq = [M.Instant((135, 135, 200, 135), 2.0), M.Instant((120.5, 100, 60, 200), 1.25)]
    path = tmp_path / 'm.csv'
    M.save_csv(path, seq)
    text = path.read_text().splitlines()
    assert text[0] == 'step,yaw,shoulder,elbow,scoop,time_s'
    assert text[2] == '2,120.5,100,60,200,1.25'
    back = M.load_csv(path, CFG['min_deg'], CFG['max_deg'])
    assert [i.angles for i in back] == [i.angles for i in seq]
    assert [i.time_s for i in back] == [2.0, 1.25]


def test_csv_timestamp_is_optional_and_roundtrips(tmp_path):
    stamped = [M.Instant((135, 135, 200, 135), 2.0, '2026-12-24 10:00:00'), M.Instant((120, 100, 60, 200), 1.0)]
    path = tmp_path / 's.csv'
    M.save_csv(path, stamped)
    assert path.read_text().splitlines()[0] == 'step,yaw,shoulder,elbow,scoop,time_s,timestamp'
    back = M.load_csv(path, CFG['min_deg'], CFG['max_deg'])
    assert [i.stamp for i in back] == ['2026-12-24 10:00:00', '']
    plain = tmp_path / 'p.csv'
    M.save_csv(plain, [M.Instant((135, 135, 200, 135), 2.0)])
    assert plain.read_text().splitlines()[0] == 'step,yaw,shoulder,elbow,scoop,time_s'     # old format unchanged


@pytest.mark.parametrize('body, message', [
    ('', 'empty'),
    ('a,b\n1,2\n', 'header must contain'),
    ('step,yaw,shoulder,elbow,scoop,time_s\n1,135,135,200,x,2\n', 'line 2'),
    ('step,yaw,shoulder,elbow,scoop,time_s\n1,135,135,200,135,0\n', 'time must be'),
    ('step,yaw,shoulder,elbow,scoop,time_s\n1,10,135,200,135,2\n', 'below its limit'),
    ('step,yaw,shoulder,elbow,scoop,time_s\n1,135,135,270,135,2\n', 'above its limit'),
    ('step,yaw,shoulder,elbow,scoop,time_s\n1,135,135,200,300,2\n', 'outside 0..270'),
    ('step,yaw,shoulder,elbow,scoop,time_s\n', 'no instants'),
])
def test_bad_csv_is_rejected_with_a_reason(tmp_path, body, message):
    path = tmp_path / 'bad.csv'
    path.write_text(body)
    with pytest.raises(ValueError, match=message):
        M.load_csv(path, CFG['min_deg'], CFG['max_deg'])


def test_sample_interpolates_linearly_and_clamps():
    start = (90, 40, 170, 160)
    seq = [M.Instant((100, 50, 160, 140), 2.0), M.Instant((100, 90, 160, 140), 1.0)]
    assert M.sample(start, seq, 0) == start
    assert M.sample(start, seq, 1.0) == pytest.approx((95, 45, 165, 150))
    assert M.sample(start, seq, 2.0) == pytest.approx((100, 50, 160, 140))
    assert M.sample(start, seq, 2.5) == pytest.approx((100, 70, 160, 140))
    assert M.sample(start, seq, 99) == (100, 90, 160, 140)
    assert M.total_time(seq) == 3.0
    assert [M.current_step(seq, t) for t in (0, 1.9, 2.0, 2.9, 5)] == [1, 1, 2, 2, 2]


def test_speed_estimates():
    start = (90, 40, 170, 160)
    seq = [M.Instant((90, 100, 170, 160), 2.0)]
    assert M.segment_speeds(start, seq) == [30.0]
    assert M.min_time_for(start, seq[0].angles, 60) == 1.0


# ---------------------------------------------------------------- drawing geometry

def test_straight_up_pose():
    pts = K.joint_points(CFG, CFG['home_deg'])               # the home pose: all three links in one horizontal line
    assert pts[1] == pytest.approx((23, 0), abs=1e-9)
    assert pts[2] == pytest.approx((41, 0), abs=1e-9)
    assert pts[3] == pytest.approx((53, 0), abs=1e-9)           # 23 + 18 + 12 forward
    # a lower shoulder angle raises the arm, a higher one swings it down (checked on the real arm)
    assert K.joint_points(CFG, [135, 100, 200, 135])[3][1] > 0
    assert K.joint_points(CFG, [135, 170, 200, 135])[3][1] < 0


def test_drag_inverts_the_drawing():
    pose = [135, 100, 60, 100]
    for joint in (1, 2, 3):
        target = K.joint_points(CFG, pose)[joint]
        assert K.angle_for_drag(CFG, pose, joint, target) == pytest.approx(pose[joint], abs=1e-6)


def test_yaw_dial_roundtrip_and_clamp():
    assert K.yaw_dial_angle(CFG, 135) == 0
    assert K.yaw_from_dial(CFG, K.yaw_dial_angle(CFG, 120)) == pytest.approx(120)
    assert K.yaw_from_dial(CFG, 300) == CFG['max_deg'][0] and K.yaw_from_dial(CFG, -300) == CFG['min_deg'][0]


# ---------------------------------------------------------------- controller against the board model

def start(limits_confirmed=True):
    board = SimArmBoard(limits_confirmed)
    ctl = ArmController(CFG, **sim_link_kwargs(board))
    ctl.start()
    end = time.monotonic() + 5
    while not ctl.connected and time.monotonic() < end:
        time.sleep(0.02)
    assert ctl.connected, ctl.link.last_error
    return board, ctl


def test_connects_and_reports_the_board():
    board, ctl = start()
    try:
        snap = ctl.snapshot()
        assert snap['connected'] and snap['state'] == 'LOCKED' and not snap['armed']
        assert snap['angles'] == [135.0, 135.0, 200.0, 135.0, 90.0]
        assert ctl.send_pose((135, 135, 200, 135)) is False        # not enabled: nothing is sent
    finally:
        ctl.close()


def test_enable_is_refused_while_the_firmware_is_locked():
    board, ctl = start(limits_confirmed=False)
    try:
        ok, text = ctl.enable()
        assert not ok and 'LIMITS_CONFIRMED = true' in text
        assert ctl.snapshot()['limits_refused'] and not ctl.snapshot()['armed']
    finally:
        ctl.close()


def test_enable_move_hold_release():
    board, ctl = start()
    try:
        assert ctl.enable()[0]
        assert ctl.snapshot()['armed']
        assert ctl.send_pose((145, 135, 200, 135))
        time.sleep(0.8)
        assert ctl.snapshot()['angles'][0] == pytest.approx(145.0, abs=0.2)
        assert ctl.snapshot()['angles'][4] == 90.0                  # the spare servo is never touched
        assert ctl.send_pose((500, -5, 999, 600))                   # clamped, not refused
        assert ctl.target[:4] == [225.0, 16.0, 260.0, 250.0]
        assert ctl.hold()
        time.sleep(0.2)
        assert ctl.snapshot()['state'] in ('HOLD', 'IDLE')
        assert ctl.relax()
        time.sleep(0.2)
        assert ctl.snapshot()['state'] == 'RELAXED' and not ctl.snapshot()['armed']
    finally:
        ctl.close()


def test_sequence_numbers_continue_from_the_board():
    board = SimArmBoard()
    board.last_j = 5000                                           # the board has seen many commands already
    ctl = ArmController(CFG, **sim_link_kwargs(board))
    ctl.start()
    try:
        end = time.monotonic() + 5
        while not ctl.connected and time.monotonic() < end:
            time.sleep(0.02)
        time.sleep(0.2)
        assert ctl.enable()[0], 'a command with a number below the board\'s would be silently ignored'
    finally:
        ctl.close()


def test_play_motion_follows_the_timing_and_lands_on_the_last_pose():
    board, ctl = start()
    try:
        assert ctl.enable()[0]
        seq = [M.Instant((145, 125, 190, 125), 0.5), M.Instant((145, 115, 190, 125), 0.5)]
        seen = []
        t0 = time.monotonic()
        ok = play_motion(ctl, (135, 135, 200, 135), seq, threading.Event(),
                         progress=lambda t, total, pose, step: seen.append((t, step)))
        elapsed = time.monotonic() - t0
        assert ok and 0.95 <= elapsed <= 1.5, elapsed
        assert seen[-1][1] == 2 and {s for _, s in seen} == {1, 2}
        time.sleep(0.6)
        assert ctl.snapshot()['angles'][:4] == pytest.approx([145, 115, 190, 125], abs=0.3)
    finally:
        ctl.close()


def test_enable_goes_to_the_home_pose_even_after_the_arm_was_elsewhere():
    board, ctl = start()
    try:
        assert ctl.enable()[0]
        assert ctl.wait_at(CFG['home_deg'], timeout=3)
        assert ctl.send_pose((100, 100, 240, 200))
        assert ctl.wait_at((100, 100, 240, 200), timeout=8)
        assert ctl.relax()
        time.sleep(0.2)
        assert ctl.snapshot()['state'] == 'RELAXED'
        assert ctl.enable()[0]                                       # re-enable: attaches where it was, then goes home
        assert ctl.wait_at(CFG['home_deg'], timeout=10), ctl.snapshot()['angles']
    finally:
        ctl.close()


def test_stop_event_holds_the_arm():
    board, ctl = start()
    try:
        assert ctl.enable()[0]
        stop = threading.Event()
        seq = [M.Instant((200, 135, 200, 135), 5.0)]
        threading.Timer(0.3, stop.set).start()
        assert play_motion(ctl, (135, 135, 200, 135), seq, stop) is False
        time.sleep(0.3)
        a = ctl.snapshot()['angles'][0]
        time.sleep(0.4)
        assert ctl.snapshot()['angles'][0] == a and a < 200         # it stopped where it was
    finally:
        ctl.close()


# ---------------------------------------------------------------- command-line player

def write_motion(tmp_path):
    path = tmp_path / 'm.csv'
    M.save_csv(path, [M.Instant((140, 130, 195, 130), 0.5), M.Instant((145, 125, 190, 125), 0.5)])
    return str(path)


def test_player_exit_codes(tmp_path, capsys):
    import arm_player
    good = write_motion(tmp_path)
    assert arm_player.main([good, '--dry-run']) == 0
    assert arm_player.main([good, '--demo']) == 0
    assert 'Finished.' in capsys.readouterr().out
    assert arm_player.main([good, '--demo', '--locked']) == 1            # firmware refuses: reported, not hidden
    assert 'LIMITS_CONFIRMED' in capsys.readouterr().out
    bad = tmp_path / 'bad.csv'
    bad.write_text('step,yaw\n1,2\n')
    assert arm_player.main([str(bad)]) == 2


def test_example_motion_file_is_valid():
    steps = M.load_csv(os.path.join(ROOT, 'example_motion.csv'), CFG['min_deg'], CFG['max_deg'])
    assert len(steps) >= 3
