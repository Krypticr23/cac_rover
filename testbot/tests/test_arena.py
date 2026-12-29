"""The test course's overrides of the shared scripts. ROS sourced, no hardware."""

import hashlib
import math
import os
import pathlib
import signal
import subprocess
import sys
import time

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
SCRIPTS = ROOT / 'testbot' / 'scripts'
RUN_SHARED = str(SCRIPTS / 'run_shared.py')


def _hashes():
    return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (ROOT / 'scripts').glob('*.py')}


BEFORE = _hashes()
sys.path.insert(0, str(SCRIPTS))

import run_shared           # noqa: E402
import testbot_arena as T   # noqa: E402

T.apply()

import arena_layout as A            # noqa: E402
import autonomous_mission as M      # noqa: E402
import gen_competition as G         # noqa: E402
import gen_markers as GM            # noqa: E402
import loader_mission as L          # noqa: E402
import marker_localizer as ML       # noqa: E402
import safety_monitor as S          # noqa: E402

ENV = dict(os.environ, ROS_DOMAIN_ID='43')


def test_effective_values():
    assert (A.ARENA_X, A.ARENA_Y, A.EXCAVATION_X0) == (4.0, 3.0, 2.7)
    assert A.zone_of(0.5, 0.5) == 'start'
    assert A.zone_of(3.0, 0.5) == 'excavation'
    assert A.zone_of(*A.BERM_CENTRE) == 'construction'
    assert L.PIVOT_X == 0.0
    assert G.TAG_FAMILY == 'apriltag'
    assert (M.LOOK_X, M.LOOK_YS) == (pytest.approx(2.1), (0.5, 0.9, 1.3))
    assert M.find_pile.__defaults__ == (M.LOOK_YS,)
    assert (M.AutoLoader.BODY_F, M.AutoLoader.BODY_R, M.AutoLoader.BODY_HW) == (0.15, -0.15, 0.075)
    assert (M.AutoLoader.REAR, M.AutoLoader.HALF_W, M.AutoLoader.EDGE_MARGIN) == (-0.15, 0.075, 0.15)
    assert (S.SELF_R, S.MIN_WHEEL, S.GROUND_Z, S.MAX_RANGE) == (0.18, 0.10, 0.0, 4.0)
    # the modules the scripts hold are the patched ones
    assert M.A is A and M.L is L and ML.G is G


def test_scan_keeps_a_wall_the_competition_values_would_drop():
    import numpy as np
    T_lidar = np.eye(4)
    T_lidar[2, 3] = 0.04
    assert len(S.scan_points([0.16, 0.30], 0.0, 0.1, T_lidar)) == 1


def test_tags():
    assert [m[0] for m in G.MARKERS] == [0, 1, 2]
    # the two lines marker_localizer computes them with
    black = G.MARKER_SIDE / (1 + 2 * GM.BORDER_FRACTION)
    centre_z = 0.0 + G.MARKER_TOP - G.MARKER_SIDE / 2
    assert black == pytest.approx(0.18, abs=1e-12)
    assert centre_z == pytest.approx(0.12, abs=1e-12)
    # tag 0 faces +x: seen from the front its left edge is at smaller y
    c = ML.tag_corners_arena(*G.MARKERS[0][1:], black, centre_z)
    expect = [(0.05, 0.16, 0.21), (0.05, 0.34, 0.21), (0.05, 0.34, 0.03), (0.05, 0.16, 0.03)]
    assert c == pytest.approx(__import__('numpy').array(expect))
    for mid, x, y, yaw in G.MARKERS:
        mean = ML.tag_corners_arena(x, y, yaw, black, centre_z).mean(axis=0)
        assert mean == pytest.approx([x, y, 0.12])
    assert G.MARKERS[2][3] == pytest.approx(math.radians(90.7))


class FakeRover:
    """Just enough of AutoLoader to run the mission's own drive-only phases:
    moves are ideal and end on the first 1 mm step that satisfies `until`."""

    drive_only, servo, lane_off = True, False, 0.0
    LOOK = TRAVEL = -1.45

    def __init__(self, pose):
        self.pose = pose
        self.nose, self.face_gap, self.berm_gap = T.NOSE, T.FACE_GAP, T.BERM_GAP
        self.goals, self.stops, self.events = [], [], []

    def straight(self, v, lane_y, until, timeout=30, stall=None, heading=0.0):
        x, y, th = self.pose
        for _ in range(int(abs(v) * timeout / 0.001)):
            if until((x, lane_y, th)):
                break
            x += math.copysign(0.001, v) * math.cos(heading)
        else:
            raise AssertionError(f'straight timed out at x {x}')
        self.pose = (x, lane_y, th)
        self.stops.append((v, x, lane_y))
        return 'reached'

    def nav_to(self, x, y, yaw, **kw):
        self.goals.append((x, y, yaw))
        self.pose = (x, y, yaw)
        return True

    def event(self, kind, text):
        self.events.append(text)

    def jumps(self):
        return 0

    def now(self):
        return 0.0

    def lethal_probe(self):
        return None

    def look_for_pile(self, finder, secs=2.0):
        pass                        # no depth camera: nothing seen

    def arm_to(self, q, secs):
        pass

    def align(self, *a, **kw):
        pass

    def sleep(self, s):
        pass


def _args():
    a = dict(zip(T.MISSION_ARGS[2::2], T.MISSION_ARGS[3::2]))
    fx, fy = (float(v) for v in a['--pile'].split(','))
    return a, {'face_x': fx, 'y': fy, 'y_span': [fy, fy], 'cells': 0, 'comp': []}


def test_dig_stop():
    a, pile = _args()
    node = FakeRover((0.5, 0.5, 0.0))
    node.nose, node.face_gap = float(a['--nose']), float(a['--face-gap'])
    assert M._dig(node, pile, 2, None, None, 0.03, None) == 1
    assert node.goals == [(pytest.approx(2.10), 0.5, 0.0)]
    forward = [s for s in node.stops if s[0] > 0]
    assert len(forward) == 1
    assert forward[0][1] == pytest.approx(3.0, abs=0.002) and forward[0][2] == 0.5
    assert pile['face_x'] <= A.ARENA_X - 0.25


def test_unload_stop():
    node = FakeRover((2.10, 0.5, 0.0))
    strip = A.BERM_CENTRE[1] + float(_args()[0]['--unload-strips'])
    assert M.carry_and_unload(node, strip, None)
    assert node.goals == [(pytest.approx(1.30), 2.05, math.pi)]
    run_in = [s for s in node.stops if s[0] > 0]
    assert run_in[0][1] == pytest.approx(0.6, abs=0.002) and run_in[0][2] == 2.05
    # nose short of the berm target, and the rover ends backed off it
    assert run_in[0][1] - T.NOSE - A.BERM_TARGET[1] == pytest.approx(0.10, abs=0.002)
    assert node.pose[0] == pytest.approx(0.95, abs=0.003)


def test_every_stop_passes_the_reverse_guard():
    node = FakeRover((0, 0, 0))
    for pose in ((0.5, 0.5, 0.0), (3.0, 0.5, 0.0), (1.70, 0.5, 0.0), (0.6, 2.05, math.pi)):
        assert M.AutoLoader.rear_clear(node_with_limits(), pose), pose


def node_with_limits():
    n = FakeRover((0, 0, 0))
    for k in ('REAR', 'HALF_W', 'EDGE_MARGIN'):
        setattr(n, k, getattr(M.AutoLoader, k))
    return n


@pytest.mark.parametrize('script', ['marker_localizer.py', 'arena_keepout.py',
                                    'safety_monitor.py', 'autonomous_mission.py'])
def test_run_shared_calls_the_patched_module(script, monkeypatch):
    name = script[:-3]
    module = __import__(name)
    seen = {}

    def fake_main():
        seen['argv'] = list(sys.argv)
        seen['arena'] = (A.ARENA_X, A.ARENA_Y)

    monkeypatch.setattr(module, 'main', fake_main)
    old = sys.argv
    run_shared.main([script, '--real', '--ros-args', '-p', 'use_sim_time:=false'])
    assert seen['arena'] == (4.0, 3.0)
    assert seen['argv'][1:] == ['--real']
    assert sys.argv is old


def _spawn(*args):
    return subprocess.Popen([sys.executable, '-u', RUN_SHARED, *args], env=ENV,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


@pytest.mark.parametrize('script,expect', [
    ('arena_keepout.py', 'around the 4.0 x 3.0 m arena'),
    ('marker_localizer.py', '3 start-zone tags, black side 0.1800 m'),
    ('safety_monitor.py', 'watching for slip (scan)'),
])
def test_node_starts(script, expect):
    import select
    p = _spawn(script, '--ros-args', '-r', f'__node:=t_{script[:-3]}')
    out = b''
    try:
        end = time.time() + 30
        while expect.encode() not in out and time.time() < end:
            if select.select([p.stdout], [], [], 0.2)[0]:
                chunk = os.read(p.stdout.fileno(), 4096)
                if not chunk:
                    break
                out += chunk
    finally:
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait()
    assert expect.encode() in out, out.decode()
    assert f't_{script[:-3]}'.encode() in out, out.decode()      # --ros-args reached rclpy


def test_mission_args_parse_with_ros_args():
    # --help exits in argparse, before rclpy starts
    p = _spawn('autonomous_mission.py', *T.MISSION_ARGS, '--help', '--ros-args', '-p', 'x:=1')
    out, _ = p.communicate(timeout=30)
    assert p.returncode == 0 and '--drive-only' in out, out


def test_shared_scripts_unchanged():
    assert _hashes() == BEFORE
    assert subprocess.run(['git', '-C', str(ROOT), 'diff', '--quiet', 'HEAD', '--', 'scripts']).returncode == 0


def test_vital_nodes_take_the_launch_down():
    """Every node the bot must not drive without takes the launch down with it."""
    text = (ROOT / 'testbot' / 'launch' / 'testbot.launch.py').read_text()
    for name in ('testbot_bridge', 'sensor_bridge', 'ekf_node', 'slam_toolbox', 'robot_state_publisher',
                 'safety_monitor'):
        assert f"on_exit=vital('{name}')" in text
