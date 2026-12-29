#!/usr/bin/env python3
"""
The small test course's numbers for the shared scripts in ../../scripts.

apply() overrides their module constants IN MEMORY; no shared file is edited.
run_shared.py calls it before running a script. Importing this module patches
nothing and needs only PyYAML, so a launch file can read MISSION_ARGS from it.

Arena frame = config/arena_testbot.yaml's layout frame: its x, y and facing_deg
are used directly (yaw counter-clockwise from +x).
"""

import importlib
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SHARED_DIR = os.path.normpath(os.path.join(HERE, '..', '..', 'scripts'))
ARENA_YAML = os.path.normpath(os.path.join(HERE, '..', 'config', 'arena_testbot.yaml'))

with open(ARENA_YAML) as _f:
    COURSE = yaml.safe_load(_f)


def _box(z):
    """(xmin, xmax, ymin, ymax) of a yaml zone."""
    return (z['x'], z['x'] + z['w'], z['y'], z['y'] + z['h'])


def _centre(z):
    return (round(z['x'] + z['w'] / 2, 3), round(z['y'] + z['h'] / 2, 3))


# ------------------------------------------------------------------ course
ARENA_X, ARENA_Y = float(COURSE['arena']['width']), float(COURSE['arena']['height'])
EXCAVATION_POINT = _centre(COURSE['zones']['excavation'])     # (3.0, 0.5): the bot stands here
DUMP_POINT = _centre(COURSE['zones']['dump'])                 # (0.6, 2.05): and here
EXCAVATION_X0 = COURSE['zones']['excavation']['x']

# the robot, m from base_footprint
NOSE, TAIL, HALF_W = 0.15, -0.15, 0.075
FACE_GAP = 0.10     # nose to the (pretended) pile face at the dig stop
BERM_GAP = 0.10     # nose to the berm target's east edge at the unload stop
PILE = (round(EXCAVATION_POINT[0] + NOSE + FACE_GAP, 3), EXCAVATION_POINT[1])

# The berm target lies WEST of the dump point: the drive-only rover stops
# BERM_GAP short of its east edge and never drives onto it.
BERM_SIZE = (0.30, COURSE['zones']['dump']['h'])
_BERM_X1 = DUMP_POINT[0] - NOSE - BERM_GAP
BERM_CENTRE = (round(_BERM_X1 - BERM_SIZE[0] / 2, 3), DUMP_POINT[1])
BERM_TARGET = (BERM_CENTRE[0] - BERM_SIZE[0] / 2, BERM_CENTRE[0] + BERM_SIZE[0] / 2,
               BERM_CENTRE[1] - BERM_SIZE[1] / 2, BERM_CENTRE[1] + BERM_SIZE[1] / 2)

MISSION_ARGS = ['--real', '--drive-only',
                '--pile', f'{PILE[0]},{PILE[1]}',
                '--nose', f'{NOSE}',
                '--body', f'{NOSE},{TAIL},{HALF_W},{-HALF_W}',
                '--face-gap', f'{FACE_GAP}',
                '--berm-gap', f'{BERM_GAP}',
                '--unload-strips', '0',
                '--cycles', '1']

# ------------------------------------------------------------------ tags
TAG_BLACK = 0.18        # outer black square, m
TAG_CENTRE_Z = 0.12     # its centre above the floor, m

# (id, x, y, yaw rad); placeholders (not measured) are left out
MARKERS = [(int(i), float(m['x']), float(m['y']), math.radians(m['facing_deg']))
           for i, m in sorted(COURSE['markers'].items()) if not m.get('placeholder')]


# what scripts/calibrate_camera.py measured; TESTBOT_CAMERA_MOUNT='' switches it off (fake hardware)
MOUNT_FILE = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'camera_mount.yaml')


def camera_mount():
    path = os.environ.get('TESTBOT_CAMERA_MOUNT', MOUNT_FILE)
    if not path or not os.path.exists(path):
        return {'roll_deg': 0.0, 'pitch_deg': 0.0, 'height': 0.10, 'tag_turns': {}}
    with open(path) as f:
        return yaml.safe_load(f)


# ------------------------------------------------------------------ overrides
def _module(name):
    if SHARED_DIR not in sys.path:
        sys.path.insert(0, SHARED_DIR)
    return importlib.import_module(name)


def _arena_layout():
    # These are validated at import against competition limits; the values are
    # replaced below anyway, so an exported one must not stop the import.
    for k in ('CAC_ARENA', 'CAC_BERM'):
        os.environ.pop(k, None)
    A = _module('arena_layout')
    A.ARENA_X, A.ARENA_Y = ARENA_X, ARENA_Y
    start = _box(COURSE['zones']['start'])
    A.START, A.START_SIZE = start, (start[1] - start[0], start[3] - start[2])
    A.EXCAVATION_X0 = EXCAVATION_X0
    A.EXCAVATION_DEPTH = ARENA_X - EXCAVATION_X0
    A.EXCAVATION = (EXCAVATION_X0, ARENA_X, 0.0, ARENA_Y)
    A.OBSTACLE = (0.0, EXCAVATION_X0, 0.0, ARENA_Y)
    A.BERM_CENTRE, A.BERM_SIZE, A.BERM_TARGET = BERM_CENTRE, BERM_SIZE, BERM_TARGET
    A.BERM_RULEBOOK = (BERM_CENTRE[0], ARENA_Y - BERM_CENTRE[1])
    A.BERM_NOMINAL = BERM_SIZE
    dump = _box(COURSE['zones']['dump'])
    A.CONSTRUCTION = (0.0, dump[1], dump[2], dump[3])
    A.CONSTRUCTION_SIZE = (dump[1], dump[3] - dump[2])
    A.SCHEMATIC_CRATERS, A.SCHEMATIC_BOULDERS = [], []


def _gen_competition():
    for k in ('CAC_TAG_LAYOUT', 'CAC_TAG_FAMILY', 'CAC_TAG_TOP'):
        os.environ.pop(k, None)
    G = _module('gen_competition')
    GM = _module('gen_markers')
    G.MARKERS = list(MARKERS)
    G.TAG_FAMILY = 'apriltag'
    # marker_localizer: black = SIDE / (1 + 2 * BORDER), centre = TOP - SIDE / 2.
    # TOP comes out a little under SIDE (the white border reaches the floor);
    # gen_competition only checks that at import.
    G.MARKER_SIDE = TAG_BLACK * (1 + 2 * GM.BORDER_FRACTION)
    G.MARKER_TOP = TAG_CENTRE_Z + G.MARKER_SIDE / 2


def _loader_mission():
    _module('loader_mission').PIVOT_X = 0.0


def _marker_localizer():
    # face_off: the sim's tag stands 11 mm proud of its plate's centre; the yaml
    # positions are the printed face itself.
    ml = _module('marker_localizer')
    ml.tag_corners_arena.__defaults__ = (0.0,)
    mount = camera_mount()
    turns = mount['tag_turns']
    dz = mount.get('tag_centre_z', TAG_CENTRE_Z) - TAG_CENTRE_Z
    init = ml.MarkerLocalizer.__init__

    def turned(self):                    # a tag hung turned: its corners in the order the detector gives them
        init(self)
        for i, n in turns.items():
            if i in self.tags:
                self.tags[i] = np.roll(self.tags[i], -n, axis=0)
        for i in self.tags:
            self.tags[i] = self.tags[i] + [0.0, 0.0, dz]

    ml.MarkerLocalizer.__init__ = turned


def _autonomous_mission():
    M = _module('autonomous_mission')
    M.LOOK_X = EXCAVATION_X0 - 0.6
    M.LOOK_YS = (EXCAVATION_POINT[1], EXCAVATION_POINT[1] + 0.4, EXCAVATION_POINT[1] + 0.8)
    M.find_pile.__defaults__ = (M.LOOK_YS,)     # bound when the function was defined
    M.LOOK_NEAR = 0.4
    M.BACK_V = -0.15
    r = M.AutoLoader
    r.BODY_F, r.BODY_R, r.REAR = NOSE, TAIL, TAIL
    r.BODY_HW = r.HALF_W = HALF_W
    r.EDGE_MARGIN = 0.15
    r.GOAL_MARGIN = r.SWEEP_MARGIN = 0.05


def _safety_monitor():
    S = _module('safety_monitor')
    S.SELF_R = 0.18         # the bot's corners are 0.17 m from its centre
    S.GROUND_Z = 0.0        # level 2D LiDAR, low on a small bot: nothing is "ground"
    S.MIN_WHEEL = 0.10      # pulsed motors cover little ground in the 2 s window
    S.MAX_RANGE = 4.0       # Delta2C


_SCRIPT_PATCHES = {'marker_localizer': _marker_localizer,
                   'autonomous_mission': _autonomous_mission,
                   'safety_monitor': _safety_monitor}


def apply(script=None):
    """Patch the shared modules for `script` (module name, e.g. 'safety_monitor'),
    or all of them if None. Safe to call again."""
    _arena_layout()         # first: the others read it, some at import
    _gen_competition()
    _loader_mission()
    for name, patch in _SCRIPT_PATCHES.items():
        if script is None or script == name:
            patch()
