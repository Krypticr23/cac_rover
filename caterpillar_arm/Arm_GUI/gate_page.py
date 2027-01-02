"""The GATE page of arm_gui.py: settings, hold-to-move buttons and the GATE ACTION button for the 5th servo."""
import os
import time
import tkinter as tk
from tkinter import filedialog, messagebox, simpledialog, ttk

import arm_gate as G
import gate_history as H

BG, PANEL, FG, DIM = '#1b1e24', '#252932', '#e6e6e6', '#8a919e'
GREEN, YELLOW, RED = '#5fd38d', '#f2c14e', '#f0615d'
ROW_COLORS = {'upper': '#4ea1ff', 'normal': '#7bd88f', 'lower': '#ffb454'}
POLL_MS = 10


class GatePage(tk.Frame):
    def __init__(self, parent, ctl, say, busy, button, path=G.DEFAULT_PATH, history_dir=H.DEFAULT_DIR):
        """say(text, color): the window's status line.  busy(): True while an arm motion is playing."""
        super().__init__(parent, bg=BG)
        self.ctl, self.say, self.busy, self.path = ctl, say, busy, path
        self.action = None                 # the running GateAction
        self.held = None                   # the button held down now
        self.used = False                  # this page moved the gate last, so STOP must bring it to normal
        self.linking = False
        self.save_job = None
        self.vars = {}
        self.history = H.GateHistory(history_dir)
        try:
            self.cfg = G.load(path)
        except (OSError, ValueError) as exc:
            self.cfg = G.empty()
            say('Could not read the gate settings: %s' % exc, RED)
        left = tk.Frame(self, bg=BG)
        left.pack(side='left', fill='y', anchor='n')
        self._build(left, button)
        self._build_history(button)
        self._values_changed(save=False)

    # ------------------------------------------------------------ layout

    def _build(self, parent, button):
        box = tk.Frame(parent, bg=PANEL)
        box.pack(fill='x')
        tk.Label(box, text='Gate servo settings', bg=PANEL, fg=FG, font=('TkDefaultFont', 12, 'bold')).grid(
            row=0, column=0, columnspan=4, sticky='w', padx=12, pady=(10, 2))
        tk.Label(box, text='Type the angle or the PWM: the other one follows. Saved automatically.',
                 bg=PANEL, fg=DIM).grid(row=1, column=0, columnspan=4, sticky='w', padx=12, pady=(0, 6))
        for c, text in enumerate(('', 'Angle (0-180 deg)', 'PWM (500-2500 us)', 'Time (s)')):
            tk.Label(box, text=text, bg=PANEL, fg=DIM).grid(row=2, column=c, padx=12)
        self.entries = {}
        for r, p in enumerate(G.POSITIONS):
            tk.Label(box, text=p.capitalize(), bg=PANEL, fg=ROW_COLORS[p], width=9, anchor='w',
                     font=('TkDefaultFont', 12, 'bold')).grid(row=3 + r, column=0, padx=12, pady=6)
            deg, hold = self.cfg[p]['deg'], self.cfg[p]['time_s']
            start = {'deg': '' if deg is None else '%g' % deg,
                     'us': '' if deg is None else '%.0f' % G.deg_to_us(deg),
                     'time_s': '' if hold is None else '%g' % hold}
            for c, key in enumerate(('deg', 'us', 'time_s')):
                var = tk.StringVar(value=start[key])
                var.trace_add('write', lambda *_a, pos=p, k=key: self._typed(pos, k))
                e = tk.Entry(box, textvariable=var, width=10, justify='center', bg='#12151a', fg=FG, relief='flat',
                             insertbackground=FG, highlightthickness=1, highlightbackground='#3a4050',
                             font=('TkDefaultFont', 13))
                e.grid(row=3 + r, column=1 + c, padx=12, pady=6, ipady=4)
                self.vars[p, key], self.entries[p, key] = var, e
        self.hint = tk.Label(box, text='', bg=PANEL, fg=DIM, anchor='w', justify='left')
        self.hint.grid(row=6, column=0, columnspan=4, sticky='w', padx=12, pady=(2, 10))

        man = tk.Frame(parent, bg=PANEL)
        man.pack(fill='x', pady=(10, 0))
        tk.Label(man, text='Hold a button: the gate goes there while you press. Let go: it goes back to normal.',
                 bg=PANEL, fg=FG).pack(anchor='w', padx=12, pady=(10, 4))
        row = tk.Frame(man, bg=PANEL)
        row.pack(anchor='w', padx=8, pady=(0, 10))
        self.buttons = {}
        for p, color in (('upper', '#2d5a8a'), ('normal', '#2d5a3d'), ('lower', '#8a5a2d')):
            b = button(row, p.upper(), None, color, width=12, height=2, font=('TkDefaultFont', 13, 'bold'))
            b.pack(side='left', padx=4)
            b.bind('<ButtonPress-1>', lambda e, pos=p: self.press(pos))
            b.bind('<ButtonRelease-1>', lambda e: self.release())
            self.buttons[p] = b

        act = tk.Frame(parent, bg=PANEL)
        act.pack(fill='x', pady=(10, 0))
        tk.Label(act, text='Upper, then normal, then lower, each for its time. It ends at normal.',
                 bg=PANEL, fg=FG).pack(anchor='w', padx=12, pady=(10, 4))
        row = tk.Frame(act, bg=PANEL)
        row.pack(anchor='w', padx=8, pady=(0, 10))
        self.btn_action = button(row, 'GATE ACTION', self.start_action, '#6a3d8a', width=18, height=2,
                                 font=('TkDefaultFont', 14, 'bold'))
        self.btn_action.pack(side='left', padx=4)
        self.progress = tk.Label(row, text='', bg=PANEL, fg=YELLOW, font=('TkDefaultFont', 13))
        self.progress.pack(side='left', padx=16)
        self.now = tk.Label(parent, text='', bg=BG, fg=DIM, anchor='w', font=('TkDefaultFont', 12))
        self.now.pack(fill='x', padx=12, pady=8)

    def _build_history(self, button):
        right = tk.Frame(self, bg=PANEL)
        right.pack(side='left', fill='both', expand=True, padx=(10, 0))
        tk.Label(right, text='Gate settings (history)', bg=PANEL, fg=FG, font=('TkDefaultFont', 11, 'bold')).pack(
            anchor='w', padx=8, pady=(6, 0))
        tk.Label(right, text='Click a row: its values fill the boxes (the gate does not move). Then Update selected.',
                 bg=PANEL, fg=DIM, font=('TkDefaultFont', 8)).pack(anchor='w', padx=8)
        cols = ('n', 'stamp') + H.COLUMNS
        self.tree = ttk.Treeview(right, columns=cols, show='headings', height=6, selectmode='browse')
        titles = ('#', 'Added', 'Up deg', 'Up s', 'Norm deg', 'Norm s', 'Low deg', 'Low s')
        for c, text, w in zip(cols, titles, (30, 118, 58, 44, 66, 52, 60, 46)):
            self.tree.heading(c, text=text)
            self.tree.column(c, width=w, anchor='center')
        self.tree.pack(fill='both', expand=True, padx=8, pady=6)
        self.tree.bind('<<TreeviewSelect>>', self._row_selected)
        rows = [(('ADD', self.add_row, '#2d5a3d'), ('Update selected', self.update_row), ('Delete', self.delete_row, '#6b3a2d'),
                 ('\u25b2', lambda: self.move_row(-1)), ('\u25bc', lambda: self.move_row(1))),
                (('SAVE', self.save_now, '#2d5a3d'), ('New file', self.new_file), ('Open CSV...', self.open_csv),
                 ('Save as...', self.save_as), ('EXPORT (name it)', self.export_named, '#2d5a3d'))]
        for n, specs in enumerate(rows):
            if n:
                self.file_label = tk.Label(right, text='', bg=PANEL, fg=DIM, anchor='w')
                self.file_label.pack(fill='x', padx=8, pady=(8, 0))
            row = tk.Frame(right, bg=PANEL)
            row.pack(fill='x', padx=8, pady=(2, 0))
            for spec in specs:
                button(row, *spec).pack(side='left', padx=(0, 4))
        tk.Label(right, text='Saved files (click one to load its history)', bg=PANEL, fg=FG,
                 font=('TkDefaultFont', 10, 'bold')).pack(anchor='w', padx=8, pady=(8, 0))
        lrow = tk.Frame(right, bg=PANEL)
        lrow.pack(fill='x', padx=8, pady=(0, 8))
        self.files_list = tk.Listbox(lrow, height=5, bg='#12151a', fg=FG, selectbackground='#35507a',
                                     relief='flat', activestyle='none', exportselection=False)
        self.files_list.pack(side='left', fill='x', expand=True)
        self.files_list.bind('<<ListboxSelect>>', self._file_picked)
        button(lrow, 'Refresh', self.refresh_files).pack(side='left', padx=(4, 0))
        self.file_names = []
        self.refresh_files()
        self._show_history()

    # ------------------------------------------------------------ history and files

    def _show_history(self):
        h = self.history
        self.tree.delete(*self.tree.get_children())
        for n, (cfg, stamp) in enumerate(h.rows):
            values = ['%g' % round(cfg[p][k], 1) for p in G.POSITIONS for k in ('deg', 'time_s')]
            self.tree.insert('', 'end', iid=str(n), values=[n + 1, stamp or '-'] + values)
        if h.selected is not None:
            self.tree.selection_set(str(h.selected))
            self.tree.see(str(h.selected))
        self.file_label.configure(text='File: %s%s' % (h.name or 'new (no name yet)',
                                                       '   * not saved, press SAVE' if h.dirty else ''))

    def set_settings(self, cfg):
        """Put a whole set of settings in the boxes and save it. Moves nothing."""
        self.cfg = cfg
        self.linking = True
        for p in G.POSITIONS:
            deg = cfg[p]['deg']
            self.vars[p, 'deg'].set('%g' % round(deg, 1))
            self.vars[p, 'us'].set('%.0f' % G.deg_to_us(deg))
            self.vars[p, 'time_s'].set('%g' % cfg[p]['time_s'])
        self.linking = False
        self._values_changed()

    def _row_selected(self, _e):
        sel = self.tree.selection()
        # also fires when the table is redrawn: act only on a different row
        if sel and int(sel[0]) != self.history.selected:
            self.set_settings(self.history.select(int(sel[0])))

    def add_row(self):
        if not self.history.add(self.cfg):
            self.say('Fill in all three angles and times first.', YELLOW)
        self._show_history()

    def update_row(self):
        if not self.history.update(self.cfg):
            self.say('Click a row first, and fill in every value.', YELLOW)
        self._show_history()

    def delete_row(self):
        self.history.delete()
        self._show_history()

    def move_row(self, delta):
        self.history.move(delta)
        self._show_history()

    def refresh_files(self):
        self.files_list.delete(0, 'end')
        self.file_names = []
        for name, info, when in self.history.files():
            self.file_names.append(name)
            self.files_list.insert('end', '%s    (%s, %s)' % (name, info, when))

    def keep_changes(self):
        """Before leaving a file with unsaved changes: offer to save. False = stay on it."""
        if not self.history.dirty:
            return True
        answer = messagebox.askyesnocancel('Gate history not saved', 'Save the gate history first?',
                                           parent=self.winfo_toplevel())
        if answer is None:
            return False
        return self.save_now() if answer else True

    def _ask_path(self, title, initial=''):
        top = self.winfo_toplevel()
        name = H.clean_name(simpledialog.askstring(title, 'Gate file name:', initialvalue=initial, parent=top))
        if not name:
            return None
        path = self.history.path_for(name)
        if os.path.exists(path) and not messagebox.askyesno('Overwrite?', '%s already exists. Replace it?' % name,
                                                            parent=top):
            return None
        return path

    def _write(self, path):
        try:
            self.history.save(path)
        except OSError as exc:
            self.say('Could not save: %s' % exc, RED)
            return False
        self.refresh_files()
        self._show_history()
        self.say('SAVED %d rows to %s' % (len(self.history.rows), self.history.name), GREEN)
        return True

    def save_now(self):
        path = self.history.path or self._ask_path('Save')
        return self._write(path) if path else False

    def save_as(self):
        path = filedialog.asksaveasfilename(title='Save gate history as', defaultextension='.csv',
                                            filetypes=[('CSV', '*.csv')], initialfile=self.history.name or 'gate.csv',
                                            parent=self.winfo_toplevel())
        if path:
            self._write(path)

    def export_named(self):
        path = self._ask_path('Export', os.path.splitext(self.history.name or '')[0])
        if path:
            self._write(path)

    def new_file(self):
        if not self.keep_changes():
            return
        path = self._ask_path('New file')
        if not path:
            return
        self.history.new(path)
        self._show_history()
        self.say('New gate file %s: add rows, then press SAVE.' % self.history.name, GREEN)

    def open_csv(self):
        path = filedialog.askopenfilename(title='Open gate CSV', filetypes=[('CSV', '*.csv'), ('All files', '*.*')],
                                          parent=self.winfo_toplevel())
        if path:
            self._load_path(path)

    def _file_picked(self, _e):
        sel = self.files_list.curselection()
        if sel:
            self._load_path(self.history.path_for(self.file_names[sel[0]]))

    def _load_path(self, path):
        try:
            H.load_csv(path)
        except (OSError, ValueError) as exc:
            messagebox.showerror('Cannot open', str(exc), parent=self.winfo_toplevel())
            return
        if not self.keep_changes():
            return
        self.history.open(path)
        self._show_history()
        self.say('Opened %s (%d rows).' % (self.history.name, len(self.history.rows)), GREEN)

    # ------------------------------------------------------------ settings

    def _typed(self, p, key):
        if self.linking:
            return
        text = self.vars[p, key].get().strip()
        if key == 'time_s':
            self.cfg[p]['time_s'] = G.parse(text, 0.0, G.MAX_TIME_S)
        else:
            if key == 'deg':
                deg = G.parse(text, 0.0, G.RANGE_DEG)
                other, shown = 'us', '' if deg is None else '%.0f' % G.deg_to_us(deg)
            else:
                us = G.parse(text, G.US_MIN, G.US_MAX)
                deg = None if us is None else G.us_to_deg(us)
                other, shown = 'deg', '' if deg is None else '%.1f' % deg
            self.cfg[p]['deg'] = deg
            self.linking = True
            self.vars[p, other].set(shown)
            self.linking = False
        self._values_changed()

    def _values_changed(self, save=True):
        have = {p: self.cfg[p]['deg'] is not None for p in G.POSITIONS}
        for p, b in self.buttons.items():
            b.configure(state='normal' if have[p] and have['normal'] else 'disabled')
        ready = G.complete(self.cfg)
        self.btn_action.configure(state='normal' if ready else 'disabled')
        for (p, key), e in self.entries.items():
            bad = self.vars[p, key].get().strip() and self.cfg[p]['time_s' if key == 'time_s' else 'deg'] is None
            e.configure(highlightbackground=RED if bad else '#3a4050', highlightcolor=RED if bad else '#4ea1ff')
        self.hint.configure(text='' if ready else 'Fill in all three angles and times to use GATE ACTION.', fg=YELLOW)
        if save:
            if self.save_job:
                self.after_cancel(self.save_job)
            self.save_job = self.after(500, self.save)

    def save(self):
        if self.save_job:
            self.after_cancel(self.save_job)
            self.save_job = None
        try:
            G.save(self.cfg, self.path)
        except OSError as exc:
            self.say('Could not save the gate settings: %s' % exc, RED)

    # ------------------------------------------------------------ moving

    @property
    def active(self):
        return self.action is not None or self.held is not None

    def _ready(self):
        if self.busy():
            self.say('An arm motion is playing: wait or press STOP first.', YELLOW)
        elif not self.ctl.snapshot()['armed']:
            self.say('Press ENABLE ARM first: the board turns on the arm and gate servos together.', YELLOW)
        else:
            return True
        return False

    def _go(self, deg):
        if self.ctl.set_gate(deg):
            self.used = True
            return True
        self.cancel()
        self.say('The gate command was not sent: the arm board is off or disconnected.', RED)
        return False

    def press(self, p):
        if self.buttons[p]['state'] == 'disabled' or not self._ready():
            return
        self.cancel()                      # a button takes over from a running gate action
        if self._go(self.cfg[p]['deg']):
            self.held = p
            self.progress.configure(text='%s (held)' % p.upper())

    def release(self):
        if self.held is None:
            return
        self.cancel()
        self._go_normal()

    def start_action(self):
        if self.active or not G.complete(self.cfg) or not self._ready():
            return
        self.action = G.GateAction(self.cfg, time.monotonic())
        self._poll()

    def _poll(self):
        action = self.action
        if action is None:
            return
        now = time.monotonic()
        deg = action.poll(now)
        if deg is not None and not self._go(deg):
            return
        if action.done:
            self.cancel()
            self.say('Gate action finished: gate at normal.', GREEN)
            return
        self.progress.configure(text=action.text(now))
        self.after(POLL_MS, self._poll)

    def _go_normal(self):
        deg = self.cfg['normal']['deg']
        return deg is not None and self._go(deg)

    def cancel(self):
        """Forget the running action or held button. Sends nothing."""
        self.action = self.held = None
        self.progress.configure(text='')

    def stop(self):
        """After the board was told to HOLD: bring the gate to normal if this page had moved it.

        Holding is not enough for the gate: normal is the position where it stops."""
        self.cancel()
        if self.used:
            self._go_normal()

    def slider_moved(self, deg):
        """The Gate slider on the ARM page takes over."""
        self.cancel()
        self.used = False
        self.ctl.set_gate(deg)

    def refresh(self, snap):
        """Called by the window's timer."""
        if self.active and not snap['armed']:
            self.cancel()
        a = snap['angles']
        self.now.configure(text='Gate now: %.1f deg   %.0f us' % (a[4], G.deg_to_us(a[4])) if a and snap['armed']
                           else 'Gate is off: press ENABLE ARM')

    def shutdown(self, timeout=5.0):
        """Before the window closes: save, and let the gate get to normal (closing freezes the servos)."""
        self.save()
        self.cancel()
        normal = self.cfg['normal']['deg']
        if not self.used or not self._go_normal():
            return
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            a = self.ctl.snapshot()['angles']
            if a is None or abs(a[4] - normal) <= 0.2:
                return
            time.sleep(0.02)
