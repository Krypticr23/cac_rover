#!/usr/bin/env python3
"""Arm control panel: drag the arm in a 2D drawing, record instants, play them back (Tkinter, nothing to install).

    python arm_gui.py                 # real arm: plug the arm ESP32 (ESP32_2_Sensors_Servos) into USB
    python arm_gui.py --demo          # practise with a simulated arm board, no hardware
    python arm_gui.py --demo --locked # same, but the board behaves like firmware with LIMITS_CONFIRMED = false

Use it:  1) press ENABLE ARM   2) move the arm (sliders, drag the joints on the drawing, or turn the yaw dial)
         3) set "Time to reach" and press ADD INSTANT, repeat   4) PLAY.  Every change is saved to the CSV file.
"""
import argparse
import math
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
MOTIONS_DIR = os.path.join(HERE, 'motions')     # Export saves here; the Saved files list shows this folder

import arm_kinematics as K       # noqa: E402
import arm_motion as M           # noqa: E402
import arm_touch as TT           # noqa: E402
from arm_link import ArmController, play_motion   # noqa: E402
from gate_page import GatePage   # noqa: E402

BG, PANEL, FG, DIM = '#1b1e24', '#252932', '#e6e6e6', '#8a919e'
GREEN, YELLOW, RED, BLUE = '#5fd38d', '#f2c14e', '#f0615d', '#4ea1ff'
LINK_COLORS = ('#4ea1ff', '#7bd88f', '#ffb454')
NAMES = ('Yaw', 'Shoulder', 'Elbow', 'Scoop')

SIDE_W, SIDE_H = 560, 330
ORIGIN_X, ORIGIN_Y = 240, 166        # base position on the drawing: room for the full reach in every direction
DIAL = 190


class ArmWindow:
    def __init__(self, root, ctl, cfg, csv_path):
        self.root, self.ctl, self.cfg = root, ctl, cfg
        self.csv_path = csv_path           # None = a new file that has no name yet
        self.dirty = False                 # changes not yet saved: nothing is written until SAVE
        self.pose = [float(a) for a in cfg['home_deg']]
        self.instants = []
        self.selected = None
        self.events = queue.Queue()
        self.stop_event = threading.Event()
        self.play_thread = None
        self.play_state = None             # (t, total, pose, step) from the playback thread
        self.live_job = None
        self.updating = False
        self.quiet_select = False          # True while the table is rebuilt: a selection then must not move the arm
        self.drag = None                   # ('joint', k) or ('yaw',)
        self.mode = 'sliders'              # 'sliders' (the original GUI), 'touch' (two fingers) or 'level' (scoop fix)
        self.level_deg = K.link_angles(cfg, self.pose)[2]   # scoop fix mode: scoop angle above horizontal
        self.level_goal = None             # scoop fix mode: where the finger wants the wrist (cm)
        self.level_grab = (0.0, 0.0)       # wrist minus finger at the press, so grabbing it does not jump
        self.level_t = time.monotonic()
        self.roles = TT.TouchRoles()
        self.touch_win = None              # WinTouch, created the first time touch mode is switched on
        self.mouse_touches = {}            # touch mode with a mouse: {'m1': place the wrist, 'm3': aim the scoop}
        self.rec_t0 = None                 # touch mode: time of START, None = not recording
        self.was_armed = False
        self.px_per_cm = 2.9                # 53 cm of arm = 154 px: fits up, down, forward and backward
        self.notice = ('', DIM, 0.0)

        root.title('Arm control')
        root.configure(bg=BG)
        root.protocol('WM_DELETE_WINDOW', self.on_close)
        self._style()
        self._build_top()
        main = tk.Frame(root, bg=BG)
        main.grid(row=1, column=0, sticky='nsew', padx=10)
        root.rowconfigure(1, weight=1)
        self.arm_page = main
        self.gate_page = GatePage(root, ctl, self.say, self._playing, self._button)
        self.gate_page.grid(row=1, column=0, sticky='nsew', padx=10)
        self.gate_page.grid_remove()                # the window opens on the ARM page
        self._build_left(main)
        self._build_right(main)
        self.status = tk.Label(root, text='', bg=BG, fg=DIM, anchor='w')
        self.status.grid(row=2, column=0, sticky='ew', padx=12, pady=(2, 8))
        root.bind('<Escape>', lambda e: self.stop())
        root.bind('<space>', lambda e: self.stop())

        if csv_path and os.path.exists(csv_path):
            try:
                self.instants = M.load_csv(csv_path, cfg['min_deg'], cfg['max_deg'], allow_empty=True)
                self.say('Loaded %d instants from %s' % (len(self.instants), os.path.basename(csv_path)), GREEN)
            except (OSError, ValueError) as exc:
                self.say('Could not read %s: %s' % (os.path.basename(csv_path), exc), RED)
        self._refresh_table()
        self._redraw()
        self._tick()

    # ------------------------------------------------------------------ layout

    def _style(self):
        st = ttk.Style()
        try:
            st.theme_use('clam')
        except tk.TclError:
            pass
        st.configure('Treeview', background='#12151a', fieldbackground='#12151a', foreground=FG, rowheight=24,
                     borderwidth=0)
        st.configure('Treeview.Heading', background=PANEL, foreground=FG, relief='flat')
        st.map('Treeview', background=[('selected', '#35507a')])
        st.configure('TButton', padding=4)

    def _button(self, parent, text, command, bg='#33394a', **kw):
        return tk.Button(parent, text=text, command=command, bg=bg, fg='white', activebackground=bg,
                         relief='flat', padx=10, pady=5, takefocus=0, **kw)

    def _build_top(self):
        bar = tk.Frame(self.root, bg=PANEL)
        bar.grid(row=0, column=0, sticky='ew', padx=10, pady=10)
        self.page_var = tk.StringVar(value='arm')
        for text, value in (('ARM', 'arm'), ('GATE', 'gate')):
            tk.Radiobutton(bar, text=text, value=value, variable=self.page_var, command=self._page_changed,
                           indicatoron=False, bg='#33394a', fg='white', selectcolor='#35507a', activebackground='#33394a',
                           activeforeground='white', padx=10, pady=5, takefocus=0,
                           font=('TkDefaultFont', 10, 'bold')).pack(side='left', padx=(6, 0))
        self.dot = tk.Label(bar, text='\u25cf', fg=RED, bg=PANEL, font=('TkDefaultFont', 16))
        self.dot.pack(side='left', padx=(10, 4))
        self.conn_label = tk.Label(bar, text='looking for the arm ESP32 ...', bg=PANEL, fg=FG, width=38, anchor='w')
        self.conn_label.pack(side='left')
        self.btn_enable = self._button(bar, 'ENABLE ARM', self.toggle_enable, '#2d5a3d')
        self.btn_enable.pack(side='left', padx=8, pady=6)
        self._button(bar, 'STOP (hold)', self.stop, '#a83a36', font=('TkDefaultFont', 10, 'bold')).pack(side='left', padx=4)
        self.live = tk.BooleanVar(value=True)
        tk.Checkbutton(bar, text='Live', variable=self.live, bg=PANEL, fg=FG,
                       selectcolor='#12151a', activebackground=PANEL, activeforeground=FG,
                       takefocus=0).pack(side='left', padx=12)
        tk.Label(bar, text='Max speed', bg=PANEL, fg=DIM).pack(side='left', padx=(10, 2))
        self.speed_var = tk.StringVar(value='%g' % self.cfg.get('max_speed_dps', 60))
        sp = ttk.Spinbox(bar, from_=5, to=120, increment=5, width=5, textvariable=self.speed_var,
                         command=self._speed_changed)
        sp.pack(side='left')
        sp.bind('<Return>', lambda e: self._speed_changed())
        sp.bind('<FocusOut>', lambda e: self._speed_changed())
        tk.Label(bar, text='deg/s', bg=PANEL, fg=DIM).pack(side='left', padx=(2, 10))
        self.mode_var = tk.StringVar(value='sliders')
        tk.Label(bar, text='Mode', bg=PANEL, fg=DIM).pack(side='left', padx=(10, 2))
        for text, value in (('Sliders', 'sliders'), ('Touch', 'touch'), ('Scoop fix', 'level')):
            tk.Radiobutton(bar, text=text, value=value, variable=self.mode_var, command=self._mode_changed,
                           indicatoron=False, bg='#33394a', fg='white', selectcolor='#2d5a3d', activebackground='#33394a',
                           activeforeground='white', padx=8, pady=4, takefocus=0).pack(side='left', padx=2)

    def _build_left(self, main):
        left = tk.Frame(main, bg=BG)
        left.pack(side='left', fill='y')
        self.side = tk.Canvas(left, width=SIDE_W, height=SIDE_H, bg='#101319', highlightthickness=0)
        self.side.pack()
        self.side.bind('<ButtonPress-1>', self._side_press)
        self.side.bind('<B1-Motion>', self._side_drag)
        self.side.bind('<ButtonRelease-1>', self._side_release)
        self.side.bind('<ButtonPress-3>', lambda e: self._mouse_touch('m3', e))
        self.side.bind('<B3-Motion>', lambda e: self._mouse_touch('m3', e))
        self.side.bind('<ButtonRelease-3>', lambda e: self._mouse_touch_up('m3'))

        self.touch_bar = self._build_touch_bar(left)
        self.level_bar = self._build_level_bar(left)
        low = tk.Frame(left, bg=BG)
        low.pack(fill='x', pady=(8, 0))
        self.low_frame = low
        dial_box = tk.Frame(low, bg=PANEL)
        dial_box.pack(side='left')
        tk.Label(dial_box, text='Yaw knob (top view)', bg=PANEL, fg=FG).pack(pady=(4, 0))
        self.dial = tk.Canvas(dial_box, width=DIAL, height=DIAL, bg='#101319', highlightthickness=0)
        self.dial.pack(padx=6, pady=6)
        self.dial.bind('<ButtonPress-1>', self._dial_press)
        self.dial.bind('<B1-Motion>', self._dial_drag)
        self.dial.bind('<ButtonRelease-1>', lambda e: setattr(self, 'drag', None))

        sl = tk.Frame(low, bg=PANEL)
        sl.pack(side='left', fill='both', expand=True, padx=(8, 0))
        tk.Label(sl, text='Angles (servo degrees)', bg=PANEL, fg=FG).pack(anchor='w', padx=8, pady=(4, 2))
        self.scales, self.value_labels, self.now_labels, self.scale_vars = [], [], [], []
        for i, name in enumerate(NAMES):
            row = tk.Frame(sl, bg=PANEL)
            row.pack(fill='x', padx=8, pady=3)
            tk.Label(row, text=name, bg=PANEL, fg=LINK_COLORS[i - 1] if i else FG, width=8, anchor='w').pack(side='left')
            var = tk.DoubleVar(value=self.pose[i])
            sc = tk.Scale(row, from_=self.cfg['min_deg'][i], to=self.cfg['max_deg'][i], orient='horizontal',
                          variable=var, showvalue=False, length=190, bg=PANEL, fg=FG, troughcolor='#12151a',
                          highlightthickness=0, resolution=1, takefocus=0,
                          command=lambda v, k=i: self._slider_moved(k, v))
            sc.pack(side='left')
            val = tk.Label(row, text='', bg=PANEL, fg=FG, width=5)
            val.pack(side='left')
            now = tk.Label(row, text='', bg=PANEL, fg=DIM, width=9, anchor='w')
            now.pack(side='left')
            self.scales.append(sc)
            self.scale_vars.append(var)
            self.value_labels.append(val)
            self.now_labels.append(now)
        row = tk.Frame(sl, bg=PANEL)
        row.pack(fill='x', padx=8, pady=3)
        tk.Label(row, text='Gate', bg=PANEL, fg=FG, width=8, anchor='w').pack(side='left')
        self.gate_var = tk.DoubleVar(value=90)
        tk.Scale(row, from_=0, to=180, orient='horizontal', variable=self.gate_var, showvalue=True, length=190,
                 bg=PANEL, fg=FG, troughcolor='#12151a', highlightthickness=0, resolution=1, takefocus=0,
                 command=lambda v: self.gate_page.slider_moved(float(v))).pack(side='left')
        tk.Label(sl, text='white = target     grey = angle reported by the arm', bg=PANEL, fg=DIM,
                 font=('TkDefaultFont', 8)).pack(anchor='w', padx=8, pady=(2, 6))

    def _build_right(self, main):
        right = tk.Frame(main, bg=PANEL)
        right.pack(side='left', fill='both', expand=True, padx=(10, 0))
        tk.Label(right, text='Instants (history)', bg=PANEL, fg=FG, font=('TkDefaultFont', 11, 'bold')).pack(
            anchor='w', padx=8, pady=(6, 0))
        tk.Label(right, text='Click a row: the arm goes there so you can change it, then Update selected. Time = seconds from the previous instant', bg=PANEL, fg=DIM,
                 font=('TkDefaultFont', 8)).pack(anchor='w', padx=8)
        cols = ('n', 'stamp', 'yaw', 'shoulder', 'elbow', 'scoop', 'time', 'speed')
        self.tree = ttk.Treeview(right, columns=cols, show='headings', height=3, selectmode='browse')
        for c, text, w in (('n', '#', 30), ('stamp', 'Added', 118), ('yaw', 'Yaw', 50), ('shoulder', 'Shldr', 52), ('elbow', 'Elbow', 52),
                           ('scoop', 'Scoop', 52), ('time', 'Time s', 56), ('speed', 'deg/s', 50)):
            self.tree.heading(c, text=text)
            self.tree.column(c, width=w, anchor='center')
        self.tree.tag_configure('fast', foreground=RED)
        self.tree.pack(fill='both', expand=True, padx=8, pady=6)
        self.tree.bind('<<TreeviewSelect>>', self._row_selected)
        self.tree.bind('<Double-1>', lambda e: self.go_to_selected())

        trow = tk.Frame(right, bg=PANEL)
        trow.pack(fill='x', padx=8)
        tk.Label(trow, text='Time to reach (s)', bg=PANEL, fg=FG).pack(side='left')
        self.time_var = tk.StringVar(value='%g' % self.cfg.get('default_move_time_s', 2.0))
        ttk.Spinbox(trow, from_=0.1, to=60, increment=0.5, width=6, textvariable=self.time_var).pack(side='left', padx=6)

        b1 = tk.Frame(right, bg=PANEL)
        b1.pack(fill='x', padx=8, pady=(6, 0))
        self._button(b1, 'ADD INSTANT', self.add_instant, '#2d5a3d').pack(side='left')
        self._button(b1, 'Update selected', self.update_selected).pack(side='left', padx=4)
        self._button(b1, 'Delete', self.delete_selected, '#6b3a2d').pack(side='left')
        b2 = tk.Frame(right, bg=PANEL)
        b2.pack(fill='x', padx=8, pady=(4, 0))
        self._button(b2, 'Go to selected', self.go_to_selected).pack(side='left')
        self._button(b2, '\u25b2', lambda: self.move_selected(-1)).pack(side='left', padx=4)
        self._button(b2, '\u25bc', lambda: self.move_selected(1)).pack(side='left')

        play = tk.Frame(right, bg=PANEL)
        play.pack(fill='x', padx=8, pady=(10, 0))
        self._button(play, '\u25b6  PLAY', self.play, '#2d5a8a', font=('TkDefaultFont', 10, 'bold')).pack(side='left')
        self.loop = tk.BooleanVar(value=False)
        tk.Checkbutton(play, text='Loop', variable=self.loop, bg=PANEL, fg=FG, selectcolor='#12151a',
                       activebackground=PANEL, activeforeground=FG, takefocus=0).pack(side='left', padx=10)
        self.progress = ttk.Progressbar(right, maximum=1.0)
        self.progress.pack(fill='x', padx=8, pady=(6, 0))
        self.play_label = tk.Label(right, text='', bg=PANEL, fg=DIM, anchor='w')
        self.play_label.pack(fill='x', padx=8)

        f = tk.Frame(right, bg=PANEL)
        f.pack(fill='x', padx=8, pady=(8, 8))
        self.file_label = tk.Label(f, text='', bg=PANEL, fg=DIM, anchor='w')
        self.file_label.pack(fill='x')
        fb = tk.Frame(f, bg=PANEL)
        fb.pack(fill='x', pady=(2, 0))
        self._button(fb, 'SAVE', self.save_now, '#2d5a3d', font=('TkDefaultFont', 10, 'bold')).pack(side='left', padx=(0, 4))
        self._button(fb, 'New file', self.new_file).pack(side='left', padx=(0, 4))
        self._button(fb, 'Open CSV...', self.open_csv).pack(side='left')
        self._button(fb, 'Save as...', self.save_as).pack(side='left', padx=4)
        self._button(fb, 'EXPORT (name it)', self.export_named, '#2d5a3d').pack(side='left')
        tk.Label(f, text='Saved files (click one to load its history)', bg=PANEL, fg=FG,
                 font=('TkDefaultFont', 10, 'bold')).pack(anchor='w', pady=(8, 0))
        lrow = tk.Frame(f, bg=PANEL)
        lrow.pack(fill='x')
        self.files_list = tk.Listbox(lrow, height=4, bg='#12151a', fg=FG, selectbackground='#35507a',
                                     relief='flat', activestyle='none', exportselection=False)
        self.files_list.pack(side='left', fill='x', expand=True)
        self.files_list.bind('<<ListboxSelect>>', self._file_picked)
        self._button(lrow, 'Refresh', self._refresh_files).pack(side='left', padx=(4, 0))
        self.file_names = []
        self._refresh_files()
        self._update_file_label()

    # ------------------------------------------------------------------ small helpers

    def say(self, text, color=DIM):
        self.notice = (text, color, time.monotonic())

    def max_speed(self):
        try:
            return max(5.0, min(120.0, float(self.speed_var.get())))
        except ValueError:
            return float(self.cfg.get('max_speed_dps', 60))

    def _speed_changed(self):
        v = self.max_speed()
        self.speed_var.set('%g' % v)
        self.ctl.set_speed(v)
        self._refresh_table()

    def _time_value(self):
        try:
            return max(M.MIN_TIME_S, float(self.time_var.get()))
        except ValueError:
            return float(self.cfg.get('default_move_time_s', 2.0))

    def _update_file_label(self):
        name = os.path.basename(self.csv_path) if self.csv_path else 'new (no name yet)'
        self.file_label.configure(text='File: %s%s' % (name, '   * not saved, press SAVE' if self.dirty else ''))

    def _page_changed(self):
        if self.page_var.get() == 'gate':
            self.arm_page.grid_remove()
            self.gate_page.grid()
        else:
            self.root.focus_set()                   # leave the gate page's text boxes
            self.gate_page.grid_remove()
            self.arm_page.grid()

    def _snap(self):
        return self.ctl.snapshot()

    def _playing(self):
        return self.play_thread is not None and self.play_thread.is_alive()

    # ------------------------------------------------------------------ pose editing

    def set_pose(self, i, value, live=True):
        lo, hi = self.cfg['min_deg'][i], self.cfg['max_deg'][i]
        value = max(lo, min(hi, float(value)))
        self.pose[i] = value
        self.updating = True
        self.scale_vars[i].set(round(value))
        self.updating = False
        self._redraw()
        if live:
            self._queue_live()

    def set_whole_pose(self, angles, live=True, keep_level=False):
        for i in range(4):
            self.pose[i] = max(self.cfg['min_deg'][i], min(self.cfg['max_deg'][i], float(angles[i])))
        self.updating = True
        for i in range(4):
            self.scale_vars[i].set(round(self.pose[i]))
        self.updating = False
        if not keep_level:                   # a pose from elsewhere: hold ITS scoop angle from now on
            self._level_reset()
        self._redraw()
        if live:
            self._queue_live()

    def _slider_moved(self, k, value):
        if not self.updating and not self._playing():
            self.set_pose(k, float(value))

    def _queue_live(self):
        if self.live_job is None:
            self.live_job = self.root.after(60, self._do_live)

    def _do_live(self):
        self.live_job = None
        if self.live.get() and not self._playing() and self._snap()['armed']:
            self.ctl.send_pose(self.pose)

    # ------------------------------------------------------------------ drawing

    def _px(self, x_cm, y_cm):
        return ORIGIN_X + x_cm * self.px_per_cm, ORIGIN_Y - y_cm * self.px_per_cm

    def _draw_arm(self, c, angles, colors, width, dash=None, handles=False):
        pts = [self._px(*p) for p in K.joint_points(self.cfg, angles)]
        for k in range(3):
            c.create_line(*pts[k], *pts[k + 1], fill=colors[k], width=width, capstyle='round', dash=dash)
        if handles:
            for k in range(1, 4):
                x, y = pts[k]
                c.create_oval(x - 9, y - 9, x + 9, y + 9, fill='#101319', outline=colors[k - 1], width=3)
            # scoop: a small triangle at the tip pointing along the last link
            ang = K.link_angles(self.cfg, angles)[2]
            tx, ty = pts[3]
            dx, dy = math.cos(math.radians(ang)), -math.sin(math.radians(ang))
            nx, ny = -dy, dx
            c.create_polygon(tx + dx * 16, ty + dy * 16, tx + nx * 8, ty + ny * 8, tx - nx * 8, ty - ny * 8,
                             fill=colors[2], outline='')
        return pts

    def _redraw(self):
        c = self.side
        c.delete('all')
        for cm in range(-50, 51, 10):                                 # grid every 10 cm from the base (x forward, y up)
            x, _ = self._px(cm, 0)
            c.create_line(x, 6, x, SIDE_H - 6, fill='#1c212b')
            if cm:
                c.create_text(x, SIDE_H - 8, text='%d' % cm, fill='#4a5262', font=('TkDefaultFont', 8))
        for cm in range(-50, 51, 10):
            _, y = self._px(0, cm)
            c.create_line(6, y, SIDE_W - 6, y, fill='#1c212b')
            if cm:
                c.create_text(10, y - 7, text='%d' % cm, fill='#4a5262', font=('TkDefaultFont', 8), anchor='w')
        c.create_line(6, ORIGIN_Y, SIDE_W - 6, ORIGIN_Y, fill='#3a4254', width=2)          # base level
        c.create_rectangle(ORIGIN_X - 22, ORIGIN_Y - 14, ORIGIN_X + 2, ORIGIN_Y + 40, fill='#3a4254', outline='')
        c.create_text(ORIGIN_X - 10, ORIGIN_Y + 27, text='base', fill=FG, font=('TkDefaultFont', 8))
        c.create_text(SIDE_W - 14, 12, text='side view, cm', fill=DIM, anchor='e', font=('TkDefaultFont', 8))

        if self.selected is not None and self.selected < len(self.instants):          # ghost of the selected instant
            self._draw_arm(c, self.instants[self.selected].angles, ('#3b5068',) * 3, 6, dash=(4, 3))
        actual = self._snap()['angles']
        if actual and self._snap()['armed']:                                           # where the arm really is
            self._draw_arm(c, actual[:4], ('#555c6b',) * 3, 14)
        pts = self._draw_arm(c, self.pose, LINK_COLORS, 8, handles=True)

        lengths = self.cfg['link_lengths_cm']
        for k in range(3):
            mx, my = (pts[k][0] + pts[k + 1][0]) / 2, (pts[k][1] + pts[k + 1][1]) / 2
            c.create_text(mx + 14, my - 12, text='%g cm' % lengths[k], fill=LINK_COLORS[k], font=('TkDefaultFont', 9))
        for k, name in ((1, 'shoulder'), (2, 'elbow'), (3, 'scoop')):
            x, y = pts[k]
            c.create_text(x, y + 20, text='%d\u00b0' % round(self.pose[k]), fill=FG, font=('TkDefaultFont', 9))
        if self.mode == 'level':
            x, y = pts[2]
            c.create_line(x - 60, y, x + 90, y, fill=YELLOW, dash=(3, 3))
            c.create_oval(x - 15, y - 15, x + 15, y + 15, outline=YELLOW, width=2)
            c.create_text(12, 30, anchor='w', fill=YELLOW, font=('TkDefaultFont', 9),
                          text='scoop held at %.0f\u00b0 from horizontal' % self.level_deg)
        tip = K.joint_points(self.cfg, self.pose)[3]
        c.create_text(12, 12, anchor='w', fill=DIM, font=('TkDefaultFont', 9),
                      text='scoop tip: %.0f cm forward, %.0f cm up' % tip
                           + ('   (drag the yellow ring)' if self.mode == 'level' else '   (drag the joints)'))

        for i in range(4):
            self.value_labels[i].configure(text='%d\u00b0' % round(self.pose[i]))
        self._draw_dial()

    def _draw_dial(self):
        c = self.dial
        c.delete('all')
        cx = cy = DIAL // 2
        r = 70
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline='#3a4254', width=2)
        lo = K.yaw_dial_angle(self.cfg, self.cfg['min_deg'][0])
        hi = K.yaw_dial_angle(self.cfg, self.cfg['max_deg'][0])
        lo, hi = min(lo, hi), max(lo, hi)
        c.create_arc(cx - r, cy - r, cx + r, cy + r, start=90 - hi, extent=hi - lo, style='arc',
                     outline='#35507a', width=6)
        c.create_rectangle(cx - 12, cy - 16, cx + 12, cy + 16, fill='#3a4254', outline='')
        c.create_text(cx, cy - r - 12, text='FORWARD', fill=DIM, font=('TkDefaultFont', 8))
        d = K.yaw_dial_angle(self.cfg, self.pose[0])
        px = cx + r * math.sin(math.radians(d))
        py = cy - r * math.cos(math.radians(d))
        c.create_line(cx, cy, px, py, fill=FG, width=4, capstyle='round')
        c.create_oval(px - 10, py - 10, px + 10, py + 10, fill=FG, outline=BLUE, width=3)
        c.create_text(cx, cy + r + 14, text='yaw %d\u00b0' % round(self.pose[0]), fill=FG)

    # ------------------------------------------------------------------ mouse on the drawings

    def _side_press(self, e):
        if self._playing():
            return
        if self.mode == 'touch':
            return self._mouse_touch('m1', e)
        if self.mode == 'level':
            wrist = K.joint_points(self.cfg, self.pose)[2]
            x, y = self._px(*wrist)
            if (x - e.x) ** 2 + (y - e.y) ** 2 <= 35 ** 2:
                self.drag = ('wrist',)
                fx, fy = self._cm(e.x, e.y)
                self.level_grab = (wrist[0] - fx, wrist[1] - fy)
            return
        pts = [self._px(*p) for p in K.joint_points(self.cfg, self.pose)]
        best = min(range(1, 4), key=lambda k: (pts[k][0] - e.x) ** 2 + (pts[k][1] - e.y) ** 2)
        if (pts[best][0] - e.x) ** 2 + (pts[best][1] - e.y) ** 2 <= 22 ** 2:
            self.drag = ('joint', best)
            self._side_drag(e)

    def _side_release(self, _e):
        if self.mode == 'touch':
            return self._mouse_touch_up('m1')
        self.drag = None
        self.level_goal = None               # finger lifted: the arm stays where it has got to

    def _side_drag(self, e):
        if self.mode == 'touch':
            return self._mouse_touch('m1', e)
        if self.mode == 'level':
            if self.drag == ('wrist',) and not self._playing():
                fx, fy = self._cm(e.x, e.y)
                self.level_goal = (fx + self.level_grab[0], fy + self.level_grab[1])
            return
        if not self.drag or self.drag[0] != 'joint' or self._playing():
            return
        k = self.drag[1]
        x, y = (e.x - ORIGIN_X) / self.px_per_cm, (ORIGIN_Y - e.y) / self.px_per_cm
        self.set_pose(k, K.angle_for_drag(self.cfg, self.pose, k, (x, y)))

    def _dial_press(self, e):
        if not self._playing():
            self.drag = ('yaw',)
            self._dial_drag(e)

    def _dial_drag(self, e):
        if not self.drag or self.drag[0] != 'yaw' or self._playing():
            return
        c = DIAL // 2
        deg = math.degrees(math.atan2(e.x - c, -(e.y - c)))
        self.set_pose(0, K.yaw_from_dial(self.cfg, deg))

    # ------------------------------------------------------------------ scoop fix mode

    def _cm(self, px, py):
        return (px - ORIGIN_X) / self.px_per_cm, (ORIGIN_Y - py) / self.px_per_cm

    def _build_level_bar(self, parent):
        bar = tk.Frame(parent, bg=PANEL)
        tk.Label(bar, text='Scoop angle from horizontal (+ up)', bg=PANEL, fg=FG).pack(side='left', padx=(8, 4), pady=4)
        self.level_var = tk.StringVar(value='%.0f' % self.level_deg)
        sp = ttk.Spinbox(bar, from_=-180, to=180, increment=5, width=5, textvariable=self.level_var,
                         command=self._level_entered)
        sp.pack(side='left')
        sp.bind('<Return>', lambda e: self._level_entered())
        sp.bind('<FocusOut>', lambda e: self._level_entered())
        self._button(bar, 'Flat (0)', lambda: self._level_set(0.0)).pack(side='left', padx=6)
        self._button(bar, 'Down (-90)', lambda: self._level_set(-90.0)).pack(side='left')
        return bar

    def _level_reset(self):
        """Hold the scoop angle of the present pose and forget any pending move."""
        self.level_deg = K.wrap_deg(K.link_angles(self.cfg, self.pose)[2])
        self.level_goal = None
        self.drag = None if self.drag == ('wrist',) else self.drag
        if hasattr(self, 'level_var'):
            self.level_var.set('%.0f' % self.level_deg)

    def _level_entered(self):
        try:
            value = float(self.level_var.get())
        except ValueError:
            return
        if abs(value - round(self.level_deg)) >= 0.5:
            self._level_set(value)

    def _level_set(self, deg):
        if self._playing():
            return
        self.level_deg = max(-180.0, min(180.0, deg))
        self.level_var.set('%.0f' % self.level_deg)
        self._redraw()

    def _level_tick(self):
        """Creep toward the finger and the chosen angle, no faster than the servos can follow."""
        now = time.monotonic()
        dt, self.level_t = min(0.1, now - self.level_t), now
        if self.mode != 'level' or self._playing():
            return
        turning = abs(K.wrap_deg(self.level_deg - K.link_angles(self.cfg, self.pose)[2])) >= 0.1
        if self.level_goal is None and not turning:
            return
        goal = self.level_goal or K.joint_points(self.cfg, self.pose)[2]
        pose = K.level_step(self.cfg, self.pose, goal, self.level_deg, 0.9 * self.max_speed() * dt)
        if pose is not None:
            self.set_whole_pose(pose, keep_level=True)
        elif turning:                                    # a limit: keep the angle that was reached
            self.say('The scoop cannot turn further from here (servo limit).', YELLOW)
            self.level_deg = K.wrap_deg(K.link_angles(self.cfg, self.pose)[2])
            self.level_var.set('%.0f' % self.level_deg)
            self._redraw()
        else:
            wx, wy = K.joint_points(self.cfg, self.pose)[2]
            if math.hypot(goal[0] - wx, goal[1] - wy) > 1.5:
                self.say('Cannot go further that way with the scoop at this angle.', YELLOW)

    # ------------------------------------------------------------------ touch mode (two fingers)

    def _build_touch_bar(self, parent):
        bar = tk.Frame(parent, bg=PANEL)
        tk.Label(bar, text='TOUCH: left finger places the wrist (shoulder and elbow follow), right finger turns the scoop. '
                           'Mouse: left button = wrist, right button = scoop.',
                 bg=PANEL, fg=FG, wraplength=SIDE_W - 20, justify='left').pack(anchor='w', padx=8, pady=(4, 2))
        row = tk.Frame(bar, bg=PANEL)
        row.pack(fill='x', padx=8, pady=(0, 6))
        self.btn_rec = self._button(row, 'START', self.touch_start, '#2d5a3d', font=('TkDefaultFont', 11, 'bold'))
        self.btn_rec.pack(side='left')
        self.btn_rec_stop = self._button(row, 'STOP + ADD INSTANT', self.touch_stop, '#a83a36',
                                         font=('TkDefaultFont', 11, 'bold'), state='disabled')
        self.btn_rec_stop.pack(side='left', padx=8)
        self.rec_label = tk.Label(row, text='press START, move the fingers, press STOP: one instant with the time it took',
                                  bg=PANEL, fg=DIM, anchor='w')
        self.rec_label.pack(side='left', padx=6)
        return bar

    def _mode_changed(self):
        new = self.mode_var.get()
        if new == self.mode:
            return
        if self.rec_t0 is not None:
            self.touch_stop()
        self.mode = new
        self.drag = None
        self.mouse_touches.clear()
        self.touch_bar.pack_forget()
        self.level_bar.pack_forget()
        self._level_reset()
        if new == 'level':
            self.level_bar.pack(fill='x', pady=(6, 0), before=self.low_frame)
            self.say('Scoop fix: drag the yellow ring; shoulder and elbow follow, the scoop angle stays.', GREEN)
        elif new == 'touch':
            self.touch_bar.pack(fill='x', pady=(6, 0), before=self.low_frame)
            if self.touch_win is None:
                self.touch_win = TT.WinTouch(self.side, self._touch_update)
            if self.touch_win.available:
                self.say('Touch mode: place two fingers on the drawing.', GREEN)
            else:
                self.say('Touch mode with the mouse (no multi-touch here): left button = wrist, right button = scoop.', YELLOW)
        else:
            self.say('Slider mode.', GREEN)
        self._redraw()

    def _mouse_touch(self, key, e):
        if self.mode != 'touch' or self._playing():
            return
        if self.touch_win is not None and time.time() - self.touch_win.last_event < 0.6:
            return                                  # a touch screen also sends mouse events: the touch layer owns it
        self.mouse_touches[key] = (e.x, e.y)
        self._touch_update(None)

    def _mouse_touch_up(self, key):
        self.mouse_touches.pop(key, None)

    def _touch_update(self, touches):
        """touches: {id: (x, y)} from the touch screen (canvas pixels), or None to use the mouse buttons."""
        if self.mode != 'touch' or self._playing():
            return
        if touches is None:
            pos, ang = self.mouse_touches.get('m1'), self.mouse_touches.get('m3')
        else:
            pos, ang = self.roles.update(touches)
        if pos is None and ang is None:
            return
        cm = lambda p: None if p is None else ((p[0] - ORIGIN_X) / self.px_per_cm, (ORIGIN_Y - p[1]) / self.px_per_cm)  # noqa: E731
        self.set_whole_pose(K.apply_touch(self.cfg, self.pose, cm(pos), cm(ang)))
        self._fingers = (pos, ang)

    def touch_start(self):
        self.rec_t0 = time.time()
        self.btn_rec.configure(state='disabled')
        self.btn_rec_stop.configure(state='normal')
        self.say('Recording: move the arm, then press STOP.', YELLOW)

    def touch_stop(self):
        if self.rec_t0 is None:
            return
        elapsed = max(0.1, round(time.time() - self.rec_t0, 2))
        self.rec_t0 = None
        self.btn_rec.configure(state='normal')
        self.btn_rec_stop.configure(state='disabled')
        self.rec_label.configure(text='added instant %d in %.2f s' % (len(self.instants) + 1, elapsed), fg=GREEN)
        self.instants.append(M.Instant(tuple(round(a, 1) for a in self.pose), elapsed, time.strftime('%Y-%m-%d %H:%M:%S')))
        self.selected = len(self.instants) - 1
        self._changed()
        self.say('Added instant %d: %.2f s from START to STOP.' % (len(self.instants), elapsed), GREEN)

    # ------------------------------------------------------------------ arm connection

    def toggle_enable(self):
        snap = self._snap()
        if snap['armed']:
            self.stop_playback()
            self.gate_page.cancel()
            self.ctl.relax()
            self.say('Arm released: the servos are limp.', YELLOW)
            return
        if not snap['connected']:
            self.say('The arm ESP32 is not connected yet.', RED)
            return
        first = snap['state'] == 'LOCKED'
        if not messagebox.askokcancel(
                'Enable arm',
                'The arm goes to its home pose (every joint at its centre, all links in one line):\n'
                '   yaw %d, shoulder %d, elbow %d, scoop %d (degrees)\n\n'
                '%s\n\nKeep clear of the arm. Enable now?'
                % (tuple(round(a) for a in self.cfg['home_deg']) + (
                    'First enable since power-up: the servos JUMP there at once, so put the arm there first.'
                    if first else 'It moves there at the speed limit.',))):
            return
        self.say('Enabling ...', YELLOW)
        self.btn_enable.configure(state='disabled')

        def work():
            self.events.put(('enable',) + self.ctl.enable())
        threading.Thread(target=work, daemon=True).start()

    def stop(self):
        self.stop_playback()
        held = self.ctl.hold()
        self.gate_page.stop()
        if self.mode == 'level':             # drop the pending move; start again from where the arm really is
            snap = self._snap()
            if snap['armed'] and snap['angles']:
                self.set_whole_pose(snap['angles'][:4], live=False)
            else:
                self._level_reset()
        if held:
            self.say('STOP: the arm holds where it is.', YELLOW)

    # ------------------------------------------------------------------ instants

    def _instant_from_pose(self):
        return M.Instant(tuple(round(a, 1) for a in self.pose), round(self._time_value(), 2),
                         time.strftime('%Y-%m-%d %H:%M:%S'))

    def add_instant(self):
        self.instants.append(self._instant_from_pose())
        self.selected = len(self.instants) - 1
        self._changed()
        self.say('Added instant %d.' % len(self.instants), GREEN)

    def update_selected(self):
        if self.selected is None:
            self.say('Click an instant in the list first.', YELLOW)
            return
        self.instants[self.selected] = self._instant_from_pose()
        self._changed()
        self.say('Updated instant %d with the current angles and time.' % (self.selected + 1), GREEN)

    def delete_selected(self):
        if self.selected is None:
            return
        del self.instants[self.selected]
        self.selected = min(self.selected, len(self.instants) - 1) if self.instants else None
        self._changed()

    def move_selected(self, delta):
        s = self.selected
        if s is None or not 0 <= s + delta < len(self.instants):
            return
        self.instants[s], self.instants[s + delta] = self.instants[s + delta], self.instants[s]
        self.selected = s + delta
        self._changed()

    def go_to_selected(self):
        if self.selected is None:
            return
        self.set_whole_pose(self.instants[self.selected].angles)
        self.say('Moved the target to instant %d.' % (self.selected + 1), DIM)

    def _row_selected(self, _e):
        sel = self.tree.selection()
        if not sel:
            return
        self.selected = int(sel[0])
        self.time_var.set('%g' % self.instants[self.selected].time_s)
        if not self.quiet_select and not self._playing():
            self.set_whole_pose(self.instants[self.selected].angles)       # the arm follows (when armed and Live)
        self._redraw()

    def _start_pose_for_estimates(self):
        actual = self._snap()['angles']
        return tuple(actual[:4]) if actual else tuple(self.cfg['home_deg'])

    def _refresh_table(self):
        self.quiet_select = True
        self.tree.delete(*self.tree.get_children())
        limit = self.max_speed()
        speeds = M.segment_speeds(self._start_pose_for_estimates(), self.instants)
        for n, (it, sp) in enumerate(zip(self.instants, speeds)):
            self.tree.insert('', 'end', iid=str(n), tags=('fast',) if sp > limit * 1.001 else (),
                             values=(n + 1, it.stamp or '-') + tuple('%g' % round(a) for a in it.angles)
                             + ('%g' % it.time_s, '%.0f' % sp))
        if self.selected is not None and self.selected < len(self.instants):
            self.tree.selection_set(str(self.selected))
        self.root.update_idletasks()
        self.quiet_select = False
        self.progress.configure(value=0)

    def _changed(self):
        self._refresh_table()
        self.dirty = True
        self._update_file_label()
        self._redraw()

    def _save(self):
        """Write the history to the current file. True if it was written."""
        try:
            M.save_csv(self.csv_path, self.instants)
        except OSError as exc:
            self.say('Could not save %s: %s' % (self.csv_path, exc), RED)
            return False
        self.dirty = False
        self._update_file_label()
        self._refresh_files()
        return True

    def _keep_changes(self):
        """Before leaving a file with unsaved changes: offer to save. False = stay on it."""
        if not self.dirty:
            return True
        answer = messagebox.askyesnocancel('Not saved', 'Save the changes first?', parent=self.root)
        if answer is None:
            return False
        return self.save_now() if answer else True

    def open_csv(self):
        path = filedialog.askopenfilename(title='Open motion CSV', filetypes=[('CSV', '*.csv'), ('All files', '*.*')])
        if not path:
            return
        self._load_path(path)

    def _load_path(self, path):
        try:
            loaded = M.load_csv(path, self.cfg['min_deg'], self.cfg['max_deg'], allow_empty=True)
        except (OSError, ValueError) as exc:
            messagebox.showerror('Cannot open', str(exc))
            return
        if not self._keep_changes():
            return
        self.stop_playback()
        self.instants, self.selected, self.csv_path = loaded, None, path
        self._changed()
        self.dirty = False
        self._update_file_label()
        self.say('Opened %s (%d instants). Press SAVE to keep changes.' % (os.path.basename(path), len(loaded)), GREEN)

    def save_as(self):
        path = filedialog.asksaveasfilename(title='Save motion as', defaultextension='.csv',
                                            filetypes=[('CSV', '*.csv')], initialfile=os.path.basename(self.csv_path or 'motion.csv'))
        if path:
            self.csv_path = path
            if self._save():
                self.say('Saved %s' % path, GREEN)

    def _refresh_files(self):
        """List the *.csv files in the motions folder (name, steps, last saved)."""
        self.file_names = []
        self.files_list.delete(0, 'end')
        try:
            names = sorted(n for n in os.listdir(MOTIONS_DIR) if n.lower().endswith('.csv'))
        except OSError:
            names = []
        for name in names:
            path = os.path.join(MOTIONS_DIR, name)
            try:
                steps = len(M.load_csv(path, allow_empty=True))
                info = '%d steps' % steps
            except (OSError, ValueError):
                info = 'unreadable'
            when = time.strftime('%Y-%m-%d %H:%M', time.localtime(os.path.getmtime(path)))
            self.file_names.append(name)
            self.files_list.insert('end', '%s    (%s, %s)' % (name, info, when))

    def _file_picked(self, _e):
        sel = self.files_list.curselection()
        if not sel or self._playing():
            return
        self._load_path(os.path.join(MOTIONS_DIR, self.file_names[sel[0]]))

    def _ask_motion_path(self, title, prompt, initial=''):
        """Ask for a file name and return its path in the motions folder, or None if cancelled or not usable."""
        name = simpledialog.askstring(title, prompt, initialvalue=initial, parent=self.root)
        if not name:
            return None
        name = ''.join(ch for ch in name.strip() if ch not in '\\/:*?"<>|')
        if not name:
            self.say('That file name has no usable characters.', RED)
            return None
        if not name.lower().endswith('.csv'):
            name += '.csv'
        path = os.path.join(MOTIONS_DIR, name)
        if os.path.exists(path) and not messagebox.askyesno('Overwrite?', '%s already exists. Replace it?' % name):
            return None
        try:
            os.makedirs(MOTIONS_DIR, exist_ok=True)
        except OSError as exc:
            self.say('Could not create %s: %s' % (MOTIONS_DIR, exc), RED)
            return None
        return path

    def save_now(self):
        """SAVE: write to the current file; only a file with no name yet asks for one. True if saved."""
        if not self.csv_path:
            path = self._ask_motion_path('Save', 'Name of the file to save:')
            if not path:
                self.say('Not saved.', YELLOW)
                return False
            self.csv_path = path
        if not self._save():
            return False
        self.say('SAVED %d instants to %s' % (len(self.instants), os.path.basename(self.csv_path)), GREEN)
        return True

    def new_file(self):
        """Ask for a name and start an empty history under it. It is written when SAVE is pressed."""
        if not self._keep_changes():
            return
        path = self._ask_motion_path('New file', 'Name for the new file:')
        if not path:
            return
        self.stop_playback()
        self.instants, self.selected, self.csv_path = [], None, path
        self._changed()
        self.say('New file %s: add instants, then press SAVE.' % os.path.basename(path), GREEN)

    def export_named(self):
        """Ask for a file name, save the whole history under it in the motions folder and keep working in that file."""
        path = self._ask_motion_path('Export', 'File name for this history:',
                                     os.path.splitext(os.path.basename(self.csv_path or ''))[0])
        if not path:
            return
        self.csv_path = path
        if self._save():
            self.say('Exported %d instants to %s' % (len(self.instants), path), GREEN)

    # ------------------------------------------------------------------ playback

    def play(self):
        if self._playing():
            return
        if self.gate_page.active:
            self.say('The gate is moving: wait or press STOP first.', YELLOW)
            return
        if not self.instants:
            self.say('Add at least one instant first.', YELLOW)
            return
        if not self._snap()['armed']:
            self.say('Enable the arm first (ENABLE ARM).', YELLOW)
            return
        start = self._start_pose_for_estimates()
        speeds = M.segment_speeds(start, self.instants)
        limit = self.max_speed()
        fast = [n + 1 for n, s in enumerate(speeds) if s > limit * 1.001]
        if fast and not messagebox.askokcancel(
                'Too fast',
                'Steps %s ask for more than %g deg/s. The arm will lag behind the times you set.\n'
                '(Give those steps more time to fix it.)\n\nPlay anyway?' % (', '.join(map(str, fast)), limit)):
            return
        self.stop_event.clear()
        instants = list(self.instants)

        def work():
            first = True
            while True:
                cur = self.ctl.snapshot()['angles']
                if first:
                    begin = tuple(cur[:4]) if cur else start
                else:
                    begin = instants[-1].angles         # a loop continues from where the last pass ended
                ok = play_motion(self.ctl, begin, instants, self.stop_event, progress=self._progress_cb)
                first = False
                if not ok or not self.loop.get() or self.stop_event.is_set():
                    self.events.put(('played', ok))
                    return
        self.play_thread = threading.Thread(target=work, daemon=True)
        self.play_thread.start()
        self.say('Playing ...', BLUE)

    def _progress_cb(self, t, total, pose, step):
        self.play_state = (t, total, tuple(pose), step)

    def stop_playback(self):
        if self._playing():
            self.stop_event.set()
            self.play_thread.join(timeout=1.0)

    # ------------------------------------------------------------------ periodic refresh

    def _tick(self):
        if self.rec_t0 is not None:
            self.rec_label.configure(text='recording %.1f s' % (time.time() - self.rec_t0), fg=YELLOW)
        try:
            self._refresh_status()
            self._level_tick()
        except Exception as exc:                         # never let the timer die silently
            self.status.configure(text='GUI error: %s' % exc, fg=RED)
        self.root.after(50, self._tick)

    def _refresh_status(self):
        while True:
            try:
                ev = self.events.get_nowait()
            except queue.Empty:
                break
            if ev[0] == 'enable':
                self.btn_enable.configure(state='normal')
                if ev[1]:
                    self.set_whole_pose(self.cfg['home_deg'], live=False)       # the arm is on its way to home
                    actual = self._snap()['angles']
                    if actual:
                        self.gate_var.set(actual[4])                            # start the slider where the gate is
                    self.say('Arm enabled: moving to the home pose (all links in one line).', GREEN)
                else:
                    self.say('Not enabled: %s' % ev[2], RED)
            elif ev[0] == 'played':
                self.say('Playback finished.' if ev[1] else 'Playback stopped.', GREEN if ev[1] else YELLOW)
                self.play_state = None

        s = self._snap()
        armed = s['armed']
        self.gate_page.refresh(s)
        if s['connected']:
            self.dot.configure(fg=GREEN if armed else YELLOW)
            extra = ''
            if s['volts'] is not None:
                extra = '   %.1f V' % s['volts']
            if s['limits_refused']:
                extra += '   FIRMWARE LOCKED (LIMITS_CONFIRMED)'
            self.conn_label.configure(text='ESP32 #2 connected (%s)   arm: %s%s' % (
                os.path.basename(s['port']) or '?', s['state'], extra), fg=FG)
        else:
            self.dot.configure(fg=RED)
            why = (s['last_error'] or 'searching')[:60]
            self.conn_label.configure(text='arm ESP32 not connected: %s' % why, fg=YELLOW)
        self.btn_enable.configure(text='RELEASE ARM' if armed else 'ENABLE ARM', bg='#6b3a2d' if armed else '#2d5a3d')

        playing = self._playing()
        for i, sc in enumerate(self.scales):         # scoop fix: only yaw by slider, the rest follow the finger
            sc.configure(state='disabled' if playing or (i and self.mode == 'level') else 'normal')
        if playing and self.play_state:
            t, total, pose, step = self.play_state
            self.set_whole_pose(pose, live=False)
            self.progress.configure(value=t / total if total else 0)
            self.play_label.configure(text='step %d of %d    %.1f / %.1f s' % (step, len(self.instants), t, total), fg=FG)
        elif not playing:
            self.play_label.configure(text='%d instants, %.1f s in total' % (len(self.instants), M.total_time(self.instants)), fg=DIM)

        actual = s['angles']
        for i in range(4):
            self.now_labels[i].configure(text=('%.0f\u00b0' % actual[i]) if actual and armed else '')

        text, color, stamp = self.notice
        if text and time.monotonic() - stamp < 10:
            self.status.configure(text=text, fg=color)
        elif s['ovl_count']:
            self.status.configure(text='Over-current stop on the board: %s' % s['ovl_text'], fg=RED)
        elif not s['connected']:
            self.status.configure(text='Plug the arm ESP32 into USB. You can still plan and record instants without it.', fg=DIM)
        elif not armed:
            self.status.configure(text='Preview only: press ENABLE ARM to move the real arm.', fg=DIM)
        else:
            self.status.configure(text='', fg=DIM)
        if armed:
            self._redraw_actual()

    def _redraw_actual(self):
        """Keep the grey 'where the arm really is' overlay fresh without redrawing 20 times a second at rest."""
        actual = self._snap()['angles']
        key = tuple(round(a) for a in actual[:4]) if actual else None
        if key != getattr(self, '_last_actual', None):
            self._last_actual = key
            self._redraw()

    def on_close(self):
        if self.touch_win is not None:
            self.touch_win.detach()
        if not self._keep_changes() or not self.gate_page.keep_changes():
            return
        self.stop_event.set()
        self.gate_page.shutdown()
        self.root.destroy()


def parse_args(argv):
    ap = argparse.ArgumentParser(description='Arm control panel.')
    ap.add_argument('--port', default='auto', help="serial port of the arm ESP32, default 'auto' (find it)")
    ap.add_argument('--config', default=None, help='arm_config.json (link lengths, limits, drawing signs)')
    ap.add_argument('--csv', default=None, help='motion file to open (default: start a new, unnamed one)')
    ap.add_argument('--demo', action='store_true', help='simulated arm board, no hardware')
    ap.add_argument('--locked', action='store_true', help='with --demo: behave like firmware with LIMITS_CONFIRMED=false')
    return ap.parse_args(argv)


def build_controller(args, cfg):
    if args.demo:
        from arm_sim import SimArmBoard, sim_link_kwargs
        return ArmController(cfg, **sim_link_kwargs(SimArmBoard(limits_confirmed=not args.locked)))
    return ArmController(cfg, port=args.port)


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    cfg = K.load_config(args.config)
    ctl = build_controller(args, cfg)
    ctl.start()
    root = tk.Tk()
    win = ArmWindow(root, ctl, cfg, os.path.abspath(args.csv) if args.csv else None)
    try:
        root.mainloop()
    finally:
        ctl.close()
    return win


if __name__ == '__main__':
    main()
