"""The GATE page's history: rows of gate settings, and their CSV files. No GUI, no serial.

One row is a complete set of settings (angle and time for upper, normal and lower) and when it was added. Used by both
arm_gui.py and arm_web.py. The files live in gate_files/, apart from the arm's motions/.
"""
import copy
import csv
import os
import time

import arm_gate as G

DEFAULT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gate_files')
COLUMNS = tuple('%s_%s' % (p, k) for p in G.POSITIONS for k in ('deg', 'time_s'))
HEADER = ('step',) + COLUMNS + ('timestamp',)


def clean_name(name):
    """A plain *.csv file name (no folders), or None."""
    name = ''.join(ch for ch in str(name or '').strip() if ch not in '\\/:*?"<>|').lstrip('.')
    if not name:
        return None
    return name if name.lower().endswith('.csv') else name + '.csv'


def load_csv(path):
    """The rows of a gate file as (settings, timestamp). Raises ValueError with a readable message."""
    with open(path, newline='', encoding='utf-8-sig') as f:
        lines = [r for r in csv.reader(f) if any(c.strip() for c in r)]
    if not lines:
        raise ValueError('the file is empty')
    header = [c.strip().lower() for c in lines[0]]
    if any(c not in header for c in COLUMNS):
        raise ValueError('not a gate file: the header must contain %s' % ', '.join(COLUMNS))
    rows = []
    for number, line in enumerate(lines[1:], 2):
        cell = dict(zip(header, line))
        cfg = {p: {'deg': G.parse(cell.get(p + '_deg'), 0.0, G.RANGE_DEG),
                   'time_s': G.parse(cell.get(p + '_time_s'), 0.0, G.MAX_TIME_S)} for p in G.POSITIONS}
        if not G.complete(cfg):
            raise ValueError('line %d: a value is missing or out of range' % number)
        rows.append((cfg, cell.get('timestamp', '').strip()))
    return rows


class GateHistory:
    def __init__(self, folder=DEFAULT_DIR):
        self.folder = folder
        self.rows, self.selected, self.path, self.dirty = [], None, None, False

    @property
    def name(self):
        return os.path.basename(self.path) if self.path else None

    def path_for(self, name):
        return os.path.join(self.folder, name)

    # ------------------------------------------------------------ rows

    @staticmethod
    def _row(cfg):
        return copy.deepcopy(cfg), time.strftime('%Y-%m-%d %H:%M:%S')

    def add(self, cfg):
        """False if a value is still missing."""
        if not G.complete(cfg):
            return False
        self.rows.append(self._row(cfg))
        self.selected, self.dirty = len(self.rows) - 1, True
        return True

    def update(self, cfg):
        if self.selected is None or not G.complete(cfg):
            return False
        self.rows[self.selected] = self._row(cfg)
        self.dirty = True
        return True

    def select(self, index):
        """A copy of that row's settings, or None."""
        if not 0 <= index < len(self.rows):
            return None
        self.selected = index
        return copy.deepcopy(self.rows[index][0])

    def delete(self):
        if self.selected is None:
            return
        del self.rows[self.selected]
        self.selected = min(self.selected, len(self.rows) - 1) if self.rows else None
        self.dirty = True

    def move(self, delta):
        a = self.selected
        if a is None or not 0 <= a + delta < len(self.rows):
            return
        b = a + delta
        self.rows[a], self.rows[b] = self.rows[b], self.rows[a]
        self.selected, self.dirty = b, True

    # ------------------------------------------------------------ files

    def save(self, path=None):
        """Write to `path` (default: the current file) and keep working in it. Raises OSError."""
        path = path or self.path
        os.makedirs(os.path.dirname(path), exist_ok=True)
        tmp = path + '.tmp'
        with open(tmp, 'w', newline='', encoding='utf-8') as f:
            out = csv.writer(f)
            out.writerow(HEADER)
            for n, (cfg, stamp) in enumerate(self.rows, 1):
                values = ['%g' % round(cfg[p][k], 3) for p in G.POSITIONS for k in ('deg', 'time_s')]
                out.writerow([n] + values + [stamp])
        os.replace(tmp, path)
        self.path, self.dirty = path, False

    def new(self, path):
        """An empty history under this name. Written when saved."""
        self.rows, self.selected, self.path, self.dirty = [], None, path, True

    def open(self, path):
        rows = load_csv(path)                 # raises before anything is lost
        self.rows, self.selected, self.path, self.dirty = rows, None, path, False

    def files(self):
        """[name, info, last saved] for every CSV in the folder."""
        try:
            names = sorted(n for n in os.listdir(self.folder) if n.lower().endswith('.csv'))
        except OSError:
            return []
        out = []
        for name in names:
            path = self.path_for(name)
            try:
                info = '%d rows' % len(load_csv(path))
            except (OSError, ValueError):
                info = 'unreadable'
            out.append([name, info, time.strftime('%Y-%m-%d %H:%M', time.localtime(os.path.getmtime(path)))])
        return out
