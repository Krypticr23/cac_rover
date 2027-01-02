"""The whole arm GUI in a browser, with multi-touch: every finger drags its own joint.

Same modes, instants, files, playback and GATE page as arm_gui.py, plus a "2-finger joints" mode. The Jetson
serves the page and talks to the arm ESP32; the laptop touchscreen only needs a browser. Only one program can hold the
serial port, so close arm_gui.py first.

    python3 arm_web.py            # real arm
    python3 arm_web.py --demo     # simulated arm, no hardware

Open the printed address on the laptop. The key in it stops other people on the network from moving the arm.
"""
import argparse
import json
import math
import os
import secrets
import signal
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import arm_gate as G
import arm_kinematics as K
import arm_motion as M
import arm_touch as TT
import gate_history as H
from arm_link import ArmController, play_motion

HERE = os.path.dirname(os.path.abspath(__file__))
MOTIONS_DIR = os.path.join(HERE, 'motions')
PAGE_FILE = os.path.join(HERE, 'arm_web.html')
LOST_AFTER_S = 1.0          # no message from the page for this long: the arm holds where it is
MODES = ('joints', 'joints2', 'sliders', 'touch', 'level')
SAMPLE_S, LEVEL_SAMPLE_S = 1.0, 0.25    # how often a recording takes a point (scoop fix: denser)
MAX_POINTS = 1000                       # a forgotten recording stops by itself


class WebArm:
    """Everything the page shows and changes. No HTTP here, so it can be tested directly."""

    def __init__(self, ctl, cfg, motions_dir=MOTIONS_DIR, gate_path=G.DEFAULT_PATH, gate_dir=H.DEFAULT_DIR):
        self.ctl, self.cfg, self.motions_dir = ctl, cfg, motions_dir
        self.gate_path, self.gate_error = gate_path, ''
        try:
            self.gate_cfg = G.load(gate_path)
        except (OSError, ValueError) as exc:
            self.gate_cfg, self.gate_error = G.empty(), 'Could not read the gate settings: %s' % exc
        self.history = H.GateHistory(gate_dir)
        self.gate_files = self.history.files()
        self.gate_action = None          # the running GateAction
        self.gate_held = None            # the position held by a button now
        self.gate_wanted = None          # the button the page says is down (acted on only when it changes)
        self.gate_used = False           # the GATE page moved the gate last, so STOP must bring it to normal
        self.lock = threading.RLock()
        self.pose = [float(a) for a in cfg['home_deg']]
        self.mode = 'joints'
        self.live = True
        self.speed = float(cfg.get('max_speed_dps', 60))
        self.gate = 90.0
        self.epoch = 0                  # goes up on STOP / release / mode change: input sent before that is ignored
        self.last_seen = None
        self.instants, self.selected, self.name, self.dirty = [], None, None, False
        self.time_s = float(cfg.get('default_move_time_s', 2.0))
        self.roles = TT.TouchRoles()
        self.rec_t0 = None              # monotonic time of START while recording
        self.rec_last = 0.0
        self.rec_points = []            # recorded, waiting for ADD
        self.level_deg = 0.0
        self.level_goal = None
        self.level_t = time.monotonic()
        self.loop = False
        self.play_thread = None
        self.play_state = None          # (t, total, pose, step), written by the playback thread
        self.stop_event = threading.Event()
        self.notice, self.notice_n = '', 0
        self.files = []
        self._level_reset()
        self._refresh_files()
        if self.gate_error:
            self.say(self.gate_error)

    # ------------------------------------------------------------ state for the page

    def say(self, text):
        self.notice, self.notice_n = text, self.notice_n + 1

    def playing(self):
        return self.play_thread is not None and self.play_thread.is_alive()

    def state(self):
        with self.lock:
            s = self.ctl.snapshot()
            actual = s['angles'][:4] if s['angles'] and s['armed'] else None
            playing = self.playing()
            if playing and self.play_state:
                self.pose = list(self.play_state[2])
            ghost = self.instants[self.selected].angles if self.selected is not None else None
            speeds = M.segment_speeds(self._start_pose(), self.instants)
            return {
                'pose': self.pose, 'points': K.joint_points(self.cfg, self.pose),
                'actual': K.joint_points(self.cfg, actual) if actual else None, 'actual_deg': actual,
                'ghost': K.joint_points(self.cfg, ghost) if ghost else None,
                'epoch': self.epoch, 'mode': self.mode, 'live': self.live, 'speed': self.speed, 'gate': self.gate,
                'armed': s['armed'], 'connected': s['connected'], 'board': s['state'], 'volts': s['volts'],
                'locked': s['limits_refused'], 'overload': s['ovl_text'] if s['ovl_count'] else '',
                'rows': [{'stamp': i.stamp, 'angles': i.angles, 'time': i.time_s, 'speed': sp,
                          'fast': sp > self.speed * 1.001} for i, sp in zip(self.instants, speeds)],
                'selected': self.selected, 'time_s': self.time_s, 'total': M.total_time(self.instants),
                'name': self.name, 'dirty': self.dirty, 'files': self.files,
                'level_deg': self.level_deg, 'playing': playing, 'loop': self.loop,
                'play': [self.play_state[0], self.play_state[1], self.play_state[3]] if playing and self.play_state else None,
                'recording': None if self.rec_t0 is None else time.monotonic() - self.rec_t0,
                'recorded': len(self.rec_points),
                'notice': self.notice, 'notice_n': self.notice_n,
                'gate_cfg': {p: dict(r, us=None if r['deg'] is None else G.deg_to_us(r['deg']))
                             for p, r in self.gate_cfg.items()},
                'gate_ready': G.complete(self.gate_cfg),
                'gate_file': {'rows': [[stamp] + [cfg[p][k] for p in G.POSITIONS for k in ('deg', 'time_s')]
                                       for cfg, stamp in self.history.rows],
                              'selected': self.history.selected, 'name': self.history.name,
                              'dirty': self.history.dirty, 'files': self.gate_files},
                'gate_text': self.gate_action.text(time.monotonic()) if self.gate_action
                             else '%s (held)' % self.gate_held.upper() if self.gate_held else '',
                'gate_now': [s['angles'][4], G.deg_to_us(s['angles'][4])] if s['angles'] and s['armed'] else None,
            }

    def _start_pose(self):
        s = self.ctl.snapshot()
        return tuple(s['angles'][:4]) if s['angles'] else tuple(self.cfg['home_deg'])

    # ------------------------------------------------------------ pose editing

    def _set_pose(self, angles, keep_level=False, send=True):
        self.pose = K.clamp_pose(self.cfg, angles)
        if not keep_level:
            self._level_reset()
        if send and self.live:
            self.ctl.send_pose(self.pose)          # does nothing unless the arm is enabled

    def _level_reset(self):
        self.level_deg = K.wrap_deg(K.link_angles(self.cfg, self.pose)[2])
        self.level_goal = None

    def update(self, epoch=None, drags=None, yaw=None, sliders=None, touches=None, goal=None, hold=None):
        """One frame from the page.
        drags: {"1": [x_cm, y_cm], ...} joints held by fingers (1 shoulder, 2 elbow, 3 scoop)
        sliders: {"0": deg, ...}   touches: {id: [x_cm, y_cm]} for touch mode   goal: wrist target for scoop fix
        hold: 'upper' / 'normal' / 'lower' while that gate button is down"""
        with self.lock:
            self.last_seen = time.monotonic()
            if epoch != self.epoch:
                return self.state()
            if hold != self.gate_wanted:
                self.gate_wanted = hold
                if hold in G.POSITIONS:
                    self._gate_press(hold)
                else:
                    self._gate_release()
            if self.playing():
                return self.state()
            if self.mode == 'level':
                self.level_goal = tuple(goal) if goal else None
            pose = list(self.pose)
            changed = False
            held = {j: drags[str(j)] for j in (1, 2, 3) if drags and drags.get(str(j))}
            if held and self.mode in ('joints', 'joints2'):
                pose = K.free_drag(self.cfg, pose, held)
                changed = True
            elif held and self.mode == 'sliders':
                # each joint turns only itself; parents first, so a child is aimed from where its parent now is
                for joint, target in sorted(held.items()):
                    pose[joint] = K.angle_for_drag(self.cfg, pose, joint, target)
                changed = True
            if self.mode == 'touch' and touches:
                if 'm1' in touches or 'm3' in touches:                 # a mouse: left = wrist, right = scoop
                    pos, ang = touches.get('m1'), touches.get('m3')
                else:
                    pos, ang = self.roles.update(touches)
                pose = K.apply_touch(self.cfg, pose, pos, ang)
                changed = True
            elif self.mode == 'touch':
                self.roles.update({})
            for key, value in (sliders or {}).items():
                if self.mode != 'level' or key == '0':
                    pose[int(key)] = float(value)
                    changed = True
            if yaw is not None:
                pose[0] = float(yaw)
                changed = True
            if changed:
                self._set_pose(pose, keep_level=self.mode == 'level')
            return self.state()

    def tick(self, now=None):
        """Called about 20 times a second: scoop fix motion and the lost-page check."""
        now = time.monotonic() if now is None else now
        self.check_lost(now)
        with self.lock:
            self._sample(now)
            self._gate_tick(now)
            dt, self.level_t = max(0.0, min(0.1, now - self.level_t)), now
            if self.mode != 'level' or self.playing():
                return
            turning = abs(K.wrap_deg(self.level_deg - K.link_angles(self.cfg, self.pose)[2])) >= 0.1
            if self.level_goal is None and not turning:
                return
            goal = self.level_goal or K.joint_points(self.cfg, self.pose)[2]
            pose = K.level_step(self.cfg, self.pose, goal, self.level_deg, 0.9 * self.speed * dt)
            if pose is not None:
                self._set_pose(pose, keep_level=True)
            elif turning and dt > 0:
                self.level_deg = K.wrap_deg(K.link_angles(self.cfg, self.pose)[2])
                self.say('The scoop cannot turn further from here (servo limit).')

    # ------------------------------------------------------------ arm

    def enable(self):
        ok, text = self.ctl.enable()
        with self.lock:
            if ok:
                self.epoch += 1
                self.pose = [float(a) for a in self.cfg['home_deg']]
                self._level_reset()
                actual = self.ctl.snapshot()['angles']
                if actual:
                    self.gate = actual[4]
            self.say('Arm enabled: moving to the home pose.' if ok else 'Not enabled: %s' % text)
        return ok, text

    def _stop_playback(self):
        if self.playing():
            self.stop_event.set()
            self.play_thread.join(timeout=1.0)

    def _from_board(self):
        s = self.ctl.snapshot()
        if s['armed'] and s['angles']:
            self.pose = [float(a) for a in s['angles'][:4]]
        self._level_reset()

    def stop(self):
        with self.lock:
            self.epoch += 1
            self._stop_playback()
            self._record_stop()
            if self.ctl.hold():
                self.say('STOP: the arm holds where it is.')
            # holding is not enough for the gate: normal is the position where it stops
            self._gate_cancel()
            if self.gate_used and self.ctl.snapshot()['armed']:
                self._gate_normal()
            self._from_board()

    def release(self):
        with self.lock:
            self.epoch += 1
            self._stop_playback()
            self._gate_cancel()
            self.ctl.relax()
            self.say('Arm released: the servos are limp.')

    def check_lost(self, now=None):
        """Hold the arm if the page has gone quiet (laptop asleep, Wi-Fi dropped, tab closed or hidden)."""
        with self.lock:
            now = time.monotonic() if now is None else now
            if self.last_seen is None or now - self.last_seen < LOST_AFTER_S:
                return False
            self.last_seen = None
        self.stop()
        return True

    # ------------------------------------------------------------ gate

    def _gate_cancel(self):
        """Forget the running action or held button. Sends nothing."""
        self.gate_action = self.gate_held = None

    def _gate_ready(self):
        if self.playing():
            self.say('An arm motion is playing: wait or press STOP first.')
        elif not self.ctl.snapshot()['armed']:
            self.say('Press ENABLE ARM first: the board turns on the arm and gate servos together.')
        else:
            return True
        return False

    def _gate_go(self, deg):
        if self.ctl.set_gate(deg):
            self.gate, self.gate_used = deg, True
            return True
        self._gate_cancel()
        self.say('The gate command was not sent: the arm board is off or disconnected.')
        return False

    def _gate_normal(self):
        deg = self.gate_cfg['normal']['deg']
        return deg is not None and self._gate_go(deg)

    def _gate_press(self, p):
        deg = self.gate_cfg[p]['deg']
        if deg is None or self.gate_cfg['normal']['deg'] is None or not self._gate_ready():
            return
        self._gate_cancel()                  # a button takes over from a running gate action
        if self._gate_go(deg):
            self.gate_held = p

    def _gate_release(self):
        if self.gate_held is not None:
            self._gate_cancel()
            self._gate_normal()

    def _gate_tick(self, now):
        if not (self.gate_action or self.gate_held):
            return
        if not self.ctl.snapshot()['armed']:
            self._gate_cancel()
        elif self.gate_action:
            deg = self.gate_action.poll(now)
            if deg is not None and not self._gate_go(deg):
                return
            if self.gate_action.done:
                self._gate_cancel()
                self.say('Gate action finished: gate at normal.')

    def _gate_set(self, pos, key, text):
        """One settings box. An angle or a PWM value gives the same setting; a bad entry leaves it empty."""
        if pos not in G.POSITIONS or key not in ('deg', 'us', 'time_s'):
            return
        if key == 'time_s':
            self.gate_cfg[pos]['time_s'] = G.parse(text, 0.0, G.MAX_TIME_S)
        elif key == 'deg':
            self.gate_cfg[pos]['deg'] = G.parse(text, 0.0, G.RANGE_DEG)
        else:
            us = G.parse(text, G.US_MIN, G.US_MAX)
            self.gate_cfg[pos]['deg'] = None if us is None else G.us_to_deg(us)
        self._gate_store()

    def _gate_store(self):
        try:
            G.save(self.gate_cfg, self.gate_path)
        except OSError as exc:
            self.say('Could not save the gate settings: %s' % exc)

    def _gate_file(self, cmd, value, name, force):
        """The GATE page's history and file buttons. Same answers as command()."""
        h = self.history
        if cmd == 'add':
            if not h.add(self.gate_cfg):
                self.say('Fill in all three angles and times first.')
        elif cmd == 'update_row':
            if not h.update(self.gate_cfg):
                self.say('Tap a row first, and fill in every value.')
        elif cmd == 'select':
            cfg = h.select(int(value))
            if cfg:                                   # fills the boxes; the gate does not move
                self.gate_cfg = cfg
                self._gate_store()
        elif cmd == 'delete':
            h.delete()
        elif cmd == 'move':
            h.move(int(value))
        elif cmd == 'refresh':
            self.gate_files = h.files()
        elif cmd in ('save', 'save_as', 'export'):
            target = h.name if cmd == 'save' and h.name and not name else H.clean_name(name)
            if not target:
                return 'name'
            path = h.path_for(target)
            if path != h.path and not force and os.path.exists(path):
                return 'overwrite'
            try:
                h.save(path)
            except OSError as exc:
                self.say('Could not save %s: %s' % (target, exc))
                return None
            self.gate_files = h.files()
            self.say('SAVED %d rows to %s' % (len(h.rows), target))
        elif cmd == 'new':
            if h.dirty and not force:
                return 'unsaved'
            target = H.clean_name(name)
            if not target:
                return 'name'
            if os.path.exists(h.path_for(target)):
                self.say('%s already exists: pick another name.' % target)
                return None
            h.new(h.path_for(target))
            self.say('New gate file %s: add rows, then press SAVE.' % target)
        elif cmd == 'open':
            target = H.clean_name(name)
            try:
                H.load_csv(h.path_for(target or ''))
            except (OSError, ValueError) as exc:
                self.say('Cannot open: %s' % exc)
                return None
            if h.dirty and not force:
                return 'unsaved'
            h.open(h.path_for(target))
            self.say('Opened %s (%d rows).' % (target, len(h.rows)))
        return None

    def shutdown(self, timeout=5.0):
        """Before the server exits: let the gate get to normal (closing the link freezes the servos)."""
        with self.lock:
            self._stop_playback()
            self._gate_cancel()
            if not (self.gate_used and self.ctl.snapshot()['armed'] and self._gate_normal()):
                return
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            a = self.ctl.snapshot()['angles']
            if a is None or abs(a[4] - self.gate) <= 0.2:
                return
            time.sleep(0.02)

    # ------------------------------------------------------------ instants and files

    def _changed(self):
        self.dirty = True

    def _instant(self, time_s=None):
        return M.Instant(tuple(round(a, 1) for a in self.pose), round(self.time_s if time_s is None else time_s, 2),
                         time.strftime('%Y-%m-%d %H:%M:%S'))

    def _refresh_files(self):
        out = []
        try:
            names = sorted(n for n in os.listdir(self.motions_dir) if n.lower().endswith('.csv'))
        except OSError:
            names = []
        for name in names:
            path = os.path.join(self.motions_dir, name)
            try:
                info = '%d steps' % len(M.load_csv(path, allow_empty=True))
            except (OSError, ValueError):
                info = 'unreadable'
            out.append([name, info, time.strftime('%Y-%m-%d %H:%M', time.localtime(os.path.getmtime(path)))])
        self.files = out

    @staticmethod
    def clean_name(name):
        """A plain *.csv file name (no folders), or None."""
        name = ''.join(ch for ch in str(name or '').strip() if ch not in '\\/:*?"<>|').lstrip('.')
        if not name:
            return None
        return name if name.lower().endswith('.csv') else name + '.csv'

    def _write(self, name):
        try:
            os.makedirs(self.motions_dir, exist_ok=True)
            M.save_csv(os.path.join(self.motions_dir, name), self.instants)
        except OSError as exc:
            self.say('Could not save %s: %s' % (name, exc))
            return False
        self.name, self.dirty = name, False
        self._refresh_files()
        self.say('SAVED %d instants to %s' % (len(self.instants), name))
        return True

    def command(self, cmd, value=None, name=None, force=False):
        """A button on the page. Returns None, or what the page must ask first:
        'name' (a file name), 'overwrite', 'unsaved' (changes would be lost) or a warning text to confirm."""
        with self.lock:
            if cmd.startswith('gatefile_'):
                return self._gate_file(cmd[len('gatefile_'):], value, name, force)
            sel = self.selected
            if cmd in ('add', 'update_row') and value is not None:
                self.time_s = max(M.MIN_TIME_S, float(value))
            if cmd == 'mode' and value in MODES:
                self._record_stop()
                self.mode = value
                self.epoch += 1
                self.roles.update({})
                self._level_reset()
            elif cmd == 'live':
                self.live = bool(value)
            elif cmd == 'loop':
                self.loop = bool(value)
            elif cmd == 'speed':
                self.speed = max(5.0, min(120.0, float(value)))
                self.ctl.set_speed(self.speed)
            elif cmd == 'time':
                self.time_s = max(M.MIN_TIME_S, float(value))
            elif cmd == 'gate':
                self._gate_cancel()                  # the Gate slider takes over
                self.gate_used = False
                self.gate = max(0.0, min(180.0, float(value)))
                self.ctl.set_gate(self.gate)
            elif cmd == 'gate_set':
                self._gate_set(value['pos'], value['key'], value['text'])
            elif cmd == 'gate_action':
                if not (self.gate_action or self.gate_held) and G.complete(self.gate_cfg) and self._gate_ready():
                    self.gate_action = G.GateAction(self.gate_cfg, time.monotonic())
                    self._gate_tick(time.monotonic())
            elif cmd == 'level' and not self.playing():
                self.level_deg = max(-180.0, min(180.0, float(value)))
            elif cmd == 'refresh':
                self._refresh_files()
            elif cmd == 'rec_start' and self.rec_t0 is None and not self.playing():
                self.rec_t0 = self.rec_last = time.monotonic()
                self.rec_points = [self._instant()]      # the starting pose, reached in "Time to reach"
            elif cmd == 'rec_stop':
                self._record_stop()
            elif cmd == 'rec_discard':
                self.rec_t0, self.rec_points = None, []
                self.say('Recording thrown away.')
            elif cmd == 'add':
                self._record_stop()
                new = self.rec_points or [self._instant()]
                self.rec_points = []
                self.instants.extend(new)
                self.selected = len(self.instants) - 1
                self._changed()
                self.say('Added %d instants.' % len(new) if len(new) > 1 else 'Added instant %d.' % len(self.instants))
            elif cmd == 'total':
                self._set_total(float(value))
            elif cmd == 'update_row':
                if sel is None:
                    self.say('Click an instant in the list first.')
                else:
                    self.instants[sel] = self._instant()
                    self._changed()
                    self.say('Updated instant %d.' % (sel + 1))
            elif cmd == 'delete' and sel is not None:
                del self.instants[sel]
                self.selected = min(sel, len(self.instants) - 1) if self.instants else None
                self._changed()
            elif cmd == 'move' and sel is not None and 0 <= sel + int(value) < len(self.instants):
                other = sel + int(value)
                self.instants[sel], self.instants[other] = self.instants[other], self.instants[sel]
                self.selected = other
                self._changed()
            elif cmd in ('select', 'goto') and not self.playing():
                index = sel if cmd == 'goto' else int(value)
                if index is not None and 0 <= index < len(self.instants):
                    self.selected = index
                    self.time_s = self.instants[index].time_s
                    self.epoch += 1
                    self._set_pose(self.instants[index].angles)
            elif cmd == 'play':
                return self._play(force)
            elif cmd in ('save', 'save_as', 'export'):
                target = self.name if cmd == 'save' and self.name and not name else self.clean_name(name)
                if not target:
                    return 'name'
                if target != self.name and not force and os.path.exists(os.path.join(self.motions_dir, target)):
                    return 'overwrite'
                self._write(target)
            elif cmd == 'new':
                if self.dirty and not force:
                    return 'unsaved'
                target = self.clean_name(name)
                if not target:
                    return 'name'
                if os.path.exists(os.path.join(self.motions_dir, target)):
                    self.say('%s already exists: pick another name.' % target)
                    return None
                self._stop_playback()
                self.instants, self.selected, self.name, self.dirty = [], None, target, True
                self.say('New file %s: add instants, then press SAVE.' % target)
            elif cmd == 'open':
                target = self.clean_name(name)
                try:
                    loaded = M.load_csv(os.path.join(self.motions_dir, target or ''), self.cfg['min_deg'],
                                        self.cfg['max_deg'], allow_empty=True)
                except (OSError, ValueError) as exc:
                    self.say('Cannot open: %s' % exc)
                    return None
                if self.dirty and not force:
                    return 'unsaved'
                self._stop_playback()
                self.instants, self.selected, self.name, self.dirty = loaded, None, target, False
                self.say('Opened %s (%d instants).' % (target, len(loaded)))
        return None

    def _sample(self, now):
        if self.rec_t0 is None:
            return
        every = LEVEL_SAMPLE_S if self.mode == 'level' else SAMPLE_S
        if now - self.rec_last >= every - 0.01:
            self.rec_points.append(self._instant(now - self.rec_last))
            self.rec_last = now
            if len(self.rec_points) >= MAX_POINTS:
                self._record_stop()

    def _record_stop(self):
        if self.rec_t0 is None:
            return
        now = time.monotonic()
        dt = now - self.rec_last
        if dt >= M.MIN_TIME_S:
            self.rec_points.append(self._instant(dt))
        else:                                    # too soon after the last point: just take the final pose
            self.rec_points[-1].angles = self._instant().angles
        self.rec_t0 = None
        self.say('Recorded %d points. Press ADD INSTANT to add them all.' % len(self.rec_points))

    def _set_total(self, seconds):
        """Stretch or squeeze every step by the same factor so the whole file takes `seconds`."""
        total = M.total_time(self.instants)
        if not self.instants or not math.isfinite(seconds) or seconds <= 0:
            self.say('Add or open a file first, then give a time above 0.')
            return
        if seconds < M.MIN_TIME_S:
            self.say('Too short: a file cannot go below %g s.' % M.MIN_TIME_S)
            return
        factor = seconds / total
        before = len(self.instants)
        if factor < 1:                          # faster: fewer in-between points
            self.instants = M.thin(self.instants)
            while len(self.instants) > 1 and min(i.time_s for i in self.instants) * factor < M.MIN_TIME_S:
                k = min(range(len(self.instants)), key=lambda n: self.instants[n].time_s)
                k = min(k, len(self.instants) - 2)          # the final pose always stays
                self.instants[k + 1].time_s += self.instants.pop(k).time_s
            if len(self.instants) != before:
                self.selected = None
        removed = before - len(self.instants)
        note = ' %d in-between points removed.' % removed if removed else ''
        for i in self.instants:
            i.time_s = max(M.MIN_TIME_S, round(i.time_s * factor, 3))
        if self.selected is not None:
            self.time_s = self.instants[self.selected].time_s
        self._changed()
        new = M.total_time(self.instants)
        peak = max(M.segment_speeds(self._start_pose(), self.instants))
        if peak > self.speed * 1.001:
            self.say('File set to %.1f s, but that needs %.0f deg/s (max speed %g): the arm will lag. '
                     'Use about %.1f s or more.%s' % (new, peak, self.speed, new * peak / self.speed, note))
        else:
            self.say('The whole file now takes %.1f s.%s Press SAVE to keep it.' % (new, note))

    # ------------------------------------------------------------ playback

    def _play(self, force):
        if self.playing():
            return None
        if self.gate_action or self.gate_held:
            self.say('The gate is moving: wait or press STOP first.')
            return None
        if not self.instants:
            self.say('Add at least one instant first.')
            return None
        if not self.ctl.snapshot()['armed']:
            self.say('Enable the arm first (ENABLE ARM).')
            return None
        start = self._start_pose()
        fast = [str(n + 1) for n, s in enumerate(M.segment_speeds(start, self.instants)) if s > self.speed * 1.001]
        if fast and not force:
            return ('Steps %s ask for more than %g deg/s. The arm will lag behind the times you set. Play anyway?'
                    % (', '.join(fast), self.speed))
        self.stop_event.clear()
        self.play_state = None
        instants = list(self.instants)

        def progress(t, total, pose, step):
            self.play_state = (t, total, tuple(pose), step)

        def work():
            begin = start
            while play_motion(self.ctl, begin, instants, self.stop_event, progress=progress):
                if not self.loop or self.stop_event.is_set():
                    self.say('Playback finished.')
                    break
                begin = instants[-1].angles
            if self.play_state:
                self.pose = list(self.play_state[2])
            self._level_reset()
        self.play_thread = threading.Thread(target=work, daemon=True)
        self.play_thread.start()
        self.say('Playing ...')
        return None


def make_server(arm, key, host, port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def _reply(self, code, body, kind='application/json'):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code)
            self.send_header('Content-Type', kind + '; charset=utf-8')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def _allowed(self):
            given = parse_qs(urlparse(self.path).query).get('key', [''])[0]
            if secrets.compare_digest(given.encode(), key.encode()):
                return True
            self._reply(403, {'error': 'wrong key: open the address printed by arm_web.py'})
            return False

        def do_GET(self):
            if self._allowed():
                with open(PAGE_FILE, 'rb') as f:
                    self._reply(200, f.read(), 'text/html')

        def do_POST(self):
            if not self._allowed():
                return
            path = urlparse(self.path).path
            try:
                body = json.loads(self.rfile.read(int(self.headers.get('Content-Length', 0))) or '{}')
                need = None
                if path == '/update':
                    self._reply(200, arm.update(**body))
                    return
                if path == '/enable':
                    arm.enable()
                elif path == '/stop':
                    arm.stop()
                elif path == '/release':
                    arm.release()
                elif path == '/cmd':
                    need = arm.command(**body)
                else:
                    self._reply(404, {'error': 'unknown'})
                    return
                self._reply(200, dict(arm.state(), need=need))
            except (ValueError, TypeError, KeyError, IndexError) as exc:
                self._reply(400, {'error': str(exc)})

    return ThreadingHTTPServer((host, port), Handler)


def lan_address():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(('10.255.255.255', 1))          # sends nothing: only picks the outgoing interface
        return s.getsockname()[0]
    except OSError:
        return '127.0.0.1'
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser(description='Arm GUI in a browser, with multi-touch.')
    ap.add_argument('--port', default='auto', help='serial port of the arm ESP32')
    ap.add_argument('--http-port', type=int, default=8080)
    ap.add_argument('--key', default=None, help='reuse an address key (default: a new random one)')
    ap.add_argument('--demo', action='store_true', help='simulated arm board, no hardware')
    args = ap.parse_args()
    cfg = K.load_config()
    if args.demo:
        from arm_sim import SimArmBoard, sim_link_kwargs
        ctl = ArmController(cfg, **sim_link_kwargs(SimArmBoard()))
    else:
        ctl = ArmController(cfg, port=args.port)
    arm = WebArm(ctl, cfg)
    key = args.key or secrets.token_urlsafe(6)
    server = make_server(arm, key, '0.0.0.0', args.http_port)
    ctl.start()

    def watch():
        while True:
            time.sleep(0.01)                  # short: gate action times
            arm.tick()
    threading.Thread(target=watch, daemon=True).start()
    print('Open on the laptop:  http://%s:%d/?key=%s' % (lan_address(), args.http_port, key), flush=True)
    def terminate(*_):
        raise KeyboardInterrupt        # a plain kill also puts the gate back to normal
    signal.signal(signal.SIGTERM, terminate)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        arm.shutdown()
        ctl.close()


if __name__ == '__main__':
    main()
