import os
import re
import sys
import time

import pytest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ROOT)

import arm_gate as G            # noqa: E402
import arm_kinematics as K      # noqa: E402
from arm_link import ArmController                # noqa: E402
from arm_sim import SimArmBoard, sim_link_kwargs  # noqa: E402


def settings(times=(0.3, 0.2, 0.4)):
    return {p: {'deg': d, 'time_s': t} for p, d, t in zip(G.POSITIONS, (120.0, 90.0, 60.0), times)}


@pytest.mark.parametrize('name', ['ESP32_2_Servos_Only', 'ESP32_2_Sensors_Servos'])
def test_pwm_matches_the_firmware(name):
    sketch = open(os.path.join(ROOT, '..', 'Rover_Esp32', name, name + '.ino'), encoding='utf-8').read()
    gate = [float(re.search(r'%s\[5\]\s*=\s*\{([^}]*)\}' % t, sketch).group(1).split(',')[4])
            for t in ('US_MIN', 'US_MAX', 'SERVO_RANGE_DEG')]
    assert gate == [G.US_MIN, G.US_MAX, G.RANGE_DEG]
    assert G.deg_to_us(90) == 1500 and G.us_to_deg(1500) == 90


def test_settings_roundtrip_and_bad_values(tmp_path):
    path = str(tmp_path / 'g.json')
    assert G.load(path) == G.empty() and not G.complete(G.empty())
    G.save(settings(), path)
    assert G.load(path) == settings() and G.complete(G.load(path))
    bad = settings()
    bad['upper']['deg'], bad['lower']['time_s'] = 181, float('nan')
    G.save(bad, path)
    assert G.load(path)['upper']['deg'] is None and G.load(path)['lower']['time_s'] is None


def test_action_order_and_times():
    a = G.GateAction(settings((2, 1, 3)), 100.0)
    sent = [(t, d) for t in (100 + i / 10 for i in range(80)) for d in [a.poll(t)] if d is not None]
    assert [d for _t, d in sent] == [120, 90, 60, 90]
    assert [t for t, _d in sent] == pytest.approx([100, 102, 103, 106], abs=0.11)
    assert a.done


def test_zero_time_leaves_the_step_out():
    a = G.GateAction(settings((0, 0, 1)), 0.0)
    assert a.poll(0.0) == 60 and a.poll(0.5) is None and a.poll(1.0) == 90 and a.done


# ------------------------------------------------------------ the real window on the simulated board

@pytest.fixture
def win(tmp_path, monkeypatch):
    import tkinter as tk
    import arm_gui
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('no display')
    monkeypatch.setattr(arm_gui.GatePage.__init__, '__defaults__',
                        (str(tmp_path / 'gate.json'), str(tmp_path / 'gate_files')))
    board = SimArmBoard()
    cfg = K.load_config()
    ctl = ArmController(cfg, **sim_link_kwargs(board))
    ctl.start()
    w = arm_gui.ArmWindow(root, ctl, cfg, None)
    w.board = board
    w.gate_log = []
    real = ctl.set_gate
    monkeypatch.setattr(ctl, 'set_gate', lambda d: (w.gate_log.append((time.monotonic(), d)), real(d))[1])
    spin(w, 5, lambda: ctl.connected)
    assert ctl.enable()[0]
    ctl.set_speed(120)
    w.page_var.set('gate')
    w._page_changed()
    yield w
    try:
        root.destroy()
    except tk.TclError:
        pass
    ctl.close()


def spin(w, seconds, until=lambda: False):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not until():
        w.root.update()
        time.sleep(0.005)
    return until()


def fill(w, times=(0.3, 0.2, 0.4)):
    for p, row in settings(times).items():
        w.gate_page.vars[p, 'deg'].set('%g' % row['deg'])
        w.gate_page.vars[p, 'time_s'].set('%g' % row['time_s'])


def test_fields_link_enable_the_buttons_and_are_saved(win):
    g = win.gate_page
    assert g.btn_action['state'] == 'disabled' and g.buttons['upper']['state'] == 'disabled'
    fill(win)
    assert g.btn_action['state'] == 'normal' and g.vars['normal', 'us'].get() == '1500'
    g.vars['upper', 'us'].set('2000')
    assert g.vars['upper', 'deg'].get() == '135.0' and g.cfg['upper']['deg'] == 135
    spin(win, 0.7)
    assert G.load(g.path)['upper']['deg'] == 135
    g.vars['upper', 'us'].set('9999')
    assert g.btn_action['state'] == 'disabled'


def test_gate_action_runs_in_order_and_leaves_the_arm_alone(win):
    fill(win)
    g = win.gate_page
    arm = win.ctl.target[:4]
    g.btn_action.invoke()
    assert g.active
    assert spin(win, 4, lambda: not g.active)
    t, d = zip(*win.gate_log)
    assert d == (120, 90, 60, 90)
    assert [b - a for a, b in zip(t, t[1:])] == pytest.approx([0.3, 0.2, 0.4], abs=0.08)
    assert spin(win, 3, lambda: win.board.cur[4] == 90)
    assert win.ctl.target[:4] == arm


def test_hold_button_moves_while_pressed(win):
    fill(win)
    win.root.update()
    b = win.gate_page.buttons['lower']
    b.event_generate('<ButtonPress-1>', x=5, y=5)
    assert spin(win, 3, lambda: win.board.cur[4] == 60)
    spin(win, 0.2)
    assert win.board.tgt[4] == 60
    b.event_generate('<ButtonRelease-1>', x=5, y=5)
    assert spin(win, 3, lambda: win.board.cur[4] == 90)


def test_stop_cancels_the_action_and_returns_to_normal(win):
    fill(win, (5, 1, 1))
    win.gate_page.btn_action.invoke()
    assert spin(win, 3, lambda: win.board.cur[4] > 100)
    win.stop()
    assert not win.gate_page.active
    assert spin(win, 3, lambda: win.board.cur[4] == 90)


def test_closing_during_an_action_leaves_the_gate_at_normal(win):
    fill(win, (5, 1, 1))
    win.gate_page.btn_action.invoke()
    assert spin(win, 3, lambda: win.board.cur[4] > 110)
    win.on_close()
    assert win.board.cur[4] == pytest.approx(90, abs=0.3)


def test_release_arm_cancels_and_nothing_moves_when_off(win):
    fill(win, (5, 1, 1))
    g = win.gate_page
    g.btn_action.invoke()
    win.toggle_enable()
    assert not g.active
    spin(win, 0.3)
    n = len(win.gate_log)
    g.start_action()
    g.press('upper')
    assert not g.active and len(win.gate_log) == n


def test_history_rows_save_and_load(win, tmp_path):
    page = win.gate_page
    page.add_row()
    assert not page.history.rows                      # nothing filled in yet
    page.set_settings(settings())
    page.add_row()
    assert page._write(page.history.path_for('dig.csv'))
    changed = settings()
    changed['upper']['deg'] = 150.0
    page.set_settings(changed)
    page.add_row()
    page.tree.selection_set('0')
    win.root.update()
    assert page.vars['upper', 'deg'].get() == '120' and page.cfg == settings()
    assert page.files_list.size() == 1
    page.history.dirty = False
    page._load_path(page.history.path_for('dig.csv'))
    assert len(page.history.rows) == 1 and page.history.rows[0][0] == settings()
