"""The gate page's logic: the saved settings and the timed gate action. No GUI, no serial.

The gate is the 5th servo (GPIO27). The firmware takes its position as an angle, 0..180 degrees, and turns it into a
500..2500 us pulse, so an angle and a PWM value are two ways of writing the same setting.

The times count from the moment a position is COMMANDED, the same as holding the button by hand for that long. So the
time it takes the servo to get there is included.
"""
import json
import math
import os

US_MIN, US_MAX, RANGE_DEG = 500.0, 2500.0, 180.0      # US_MIN[4], US_MAX[4], SERVO_RANGE_DEG[4] in the sketch
MAX_TIME_S = 600.0
POSITIONS = ('upper', 'normal', 'lower')              # also the order of the gate action
DEFAULT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'gate_config.json')


def deg_to_us(deg):
    return US_MIN + deg / RANGE_DEG * (US_MAX - US_MIN)


def us_to_deg(us):
    return (us - US_MIN) / (US_MAX - US_MIN) * RANGE_DEG


def parse(value, lo, hi):
    """A finite number in lo..hi, or None (empty, not a number, out of range)."""
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) and lo <= v <= hi else None


def empty():
    return {p: {'deg': None, 'time_s': None} for p in POSITIONS}


def load(path=DEFAULT_PATH):
    """The saved settings. Anything missing or invalid is None; no file at all = everything None."""
    cfg = empty()
    try:
        with open(path, encoding='utf-8') as f:
            data = json.load(f)
    except FileNotFoundError:
        return cfg
    if not isinstance(data, dict):
        raise ValueError('not a gate settings file')
    for p in POSITIONS:
        row = data.get(p)
        if isinstance(row, dict):
            cfg[p] = {'deg': parse(row.get('deg'), 0.0, RANGE_DEG), 'time_s': parse(row.get('time_s'), 0.0, MAX_TIME_S)}
    return cfg


def save(cfg, path=DEFAULT_PATH):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(cfg, f, indent=2)
        f.write('\n')
    os.replace(tmp, path)


def complete(cfg):
    """True when every angle and time is there, so the gate action can run."""
    return all(cfg[p][k] is not None for p in POSITIONS for k in ('deg', 'time_s'))


class GateAction:
    """upper, then normal, then lower, each for its own time, and back to normal at the end.

    Call poll(now) often. It returns the angle to command when a new step starts, otherwise None.
    """

    def __init__(self, cfg, now):
        self.steps, t = [], now                # (name, angle, start, end)
        for p in POSITIONS:
            hold = cfg[p]['time_s']
            if hold > 0:                       # 0 seconds = leave this step out
                self.steps.append((p, cfg[p]['deg'], t, t + hold))
                t += hold
        self.steps.append(('normal', cfg['normal']['deg'], t, t))
        self.index = -1

    def poll(self, now):
        new = self.index
        while new + 1 < len(self.steps) and now >= self.steps[new + 1][2]:
            new += 1
        if new == self.index:
            return None
        self.index = new
        return self.steps[new][1]

    @property
    def done(self):
        return self.index == len(self.steps) - 1

    def text(self, now):
        name, _deg, _start, end = self.steps[max(0, self.index)]
        return '%s   %.1f s left' % (name.upper(), max(0.0, end - now))
