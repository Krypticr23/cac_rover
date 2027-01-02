"""Recorded arm motions: instants, CSV files and interpolation. Pure Python, no serial port, no GUI.

A motion is a list of instants. Each instant is a pose (4 servo angles in degrees: yaw, shoulder,
elbow, scoop) and the time in seconds the arm takes to get there FROM THE PREVIOUS INSTANT
(for the first instant: from wherever the arm is when playback starts).

CSV columns:  step,yaw,shoulder,elbow,scoop,time_s[,timestamp]   (timestamp = when the instant was added; optional)
"""
import csv
import math
from dataclasses import dataclass

JOINT_NAMES = ('yaw', 'shoulder', 'elbow', 'scoop')
FIELDS = ('step',) + JOINT_NAMES + ('time_s',)
MIN_TIME_S = 0.05


@dataclass
class Instant:
    angles: tuple          # 4 servo angles, degrees
    time_s: float          # seconds to reach this pose from the previous one
    stamp: str = ''        # when the instant was added, 'YYYY-MM-DD HH:MM:SS' (optional)

    def __post_init__(self):
        self.angles = tuple(float(a) for a in self.angles)
        self.time_s = float(self.time_s)
        self.stamp = str(self.stamp or '')


def validate(instants, min_deg=None, max_deg=None):
    """Raise ValueError (with the step number) for an unusable motion."""
    for n, it in enumerate(instants, 1):
        if len(it.angles) != 4 or not all(math.isfinite(a) for a in it.angles):
            raise ValueError('step %d: needs 4 finite angles' % n)
        if not math.isfinite(it.time_s) or it.time_s < MIN_TIME_S:
            raise ValueError('step %d: time must be at least %.1f s' % (n, MIN_TIME_S))
        for i, a in enumerate(it.angles):
            if not 0.0 <= a <= 270.0:
                raise ValueError('step %d: %s %.1f is outside 0..270' % (n, JOINT_NAMES[i], a))
            if min_deg is not None and a < min_deg[i] - 1e-6:
                raise ValueError('step %d: %s %.1f is below its limit %.0f' % (n, JOINT_NAMES[i], a, min_deg[i]))
            if max_deg is not None and a > max_deg[i] + 1e-6:
                raise ValueError('step %d: %s %.1f is above its limit %.0f' % (n, JOINT_NAMES[i], a, max_deg[i]))


def save_csv(path, instants):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        with_stamp = any(it.stamp for it in instants)         # plain files stay plain when nothing has a timestamp
        w.writerow(FIELDS + (('timestamp',) if with_stamp else ()))
        for n, it in enumerate(instants, 1):
            w.writerow([n] + ['%g' % round(a, 2) for a in it.angles] + ['%g' % round(it.time_s, 3)]
                       + ([it.stamp] if with_stamp else []))


def load_csv(path, min_deg=None, max_deg=None, allow_empty=False):
    """Read a motion file. Raises ValueError with a readable message on any problem."""
    with open(path, newline='', encoding='utf-8-sig') as f:
        rows = list(csv.reader(f))
    rows = [r for r in rows if any(c.strip() for c in r)]
    if not rows:
        raise ValueError('the file is empty')
    header = [c.strip().lower() for c in rows[0]]
    try:
        cols = [header.index(name) for name in JOINT_NAMES + ('time_s',)]
    except ValueError:
        raise ValueError('header must contain: %s (found: %s)' % (', '.join(FIELDS), ', '.join(header)))
    stamp_col = header.index('timestamp') if 'timestamp' in header else None
    out = []
    for line_no, row in enumerate(rows[1:], 2):
        try:
            vals = [float(row[c]) for c in cols]
        except (ValueError, IndexError):
            raise ValueError('line %d: expected numbers in %s' % (line_no, ', '.join(JOINT_NAMES + ('time_s',))))
        stamp = row[stamp_col].strip() if stamp_col is not None and stamp_col < len(row) else ''
        out.append(Instant(tuple(vals[:4]), vals[4], stamp))
    if not out and not allow_empty:
        raise ValueError('the file has a header but no instants')
    validate(out, min_deg, max_deg)
    return out


def total_time(instants):
    return sum(it.time_s for it in instants)


def segment_speeds(start, instants):
    """Peak joint speed (deg/s) needed for each segment, starting from the pose `start`."""
    out = []
    prev = tuple(start)
    for it in instants:
        out.append(max(abs(a - b) for a, b in zip(it.angles, prev)) / max(it.time_s, 1e-6))
        prev = it.angles
    return out


def min_time_for(prev, target, max_dps):
    """Shortest time that keeps every joint at or under `max_dps`."""
    return max(abs(a - b) for a, b in zip(target, prev)) / max(max_dps, 1e-6)


def sample(start, instants, t):
    """Pose at time `t` seconds after playback starts (linear between instants, clamped at both ends)."""
    prev = tuple(start)
    t = max(0.0, t)
    for it in instants:
        if t <= it.time_s:
            f = t / it.time_s
            return tuple(p + (a - p) * f for p, a in zip(prev, it.angles))
        t -= it.time_s
        prev = it.angles
    return tuple(prev)


def current_step(instants, t):
    """1-based number of the instant being moved towards at time `t` (last one once finished)."""
    for n, it in enumerate(instants, 1):
        if t < it.time_s:
            return n
        t -= it.time_s
    return len(instants)


def thin(instants, tolerance_deg=3.0):
    """Fewer points, same motion: drop those that a straight move between their neighbours passes within
    `tolerance_deg` of. Turns, the first and the last point stay; the total time does not change."""
    if len(instants) < 3:
        return list(instants)
    at = [0.0]
    for it in instants[1:]:
        at.append(at[-1] + it.time_s)
    keep = {0, len(instants) - 1}
    spans = [(0, len(instants) - 1)]
    while spans:
        a, b = spans.pop()
        worst, index = tolerance_deg, None
        for i in range(a + 1, b):
            f = (at[i] - at[a]) / max(at[b] - at[a], 1e-9)
            off = max(abs(p - (x + (y - x) * f))
                      for p, x, y in zip(instants[i].angles, instants[a].angles, instants[b].angles))
            if off > worst:
                worst, index = off, i
        if index is not None:
            keep.add(index)
            spans += [(a, index), (index, b)]
    out, previous = [], None
    for i in sorted(keep):
        time_s = instants[i].time_s if previous is None else at[i] - at[previous]
        out.append(Instant(instants[i].angles, time_s, instants[i].stamp))
        previous = i
    return out
