"""Talks to the arm ESP32 (ESP32_MECHANISM, Rover_Esp32/ESP32_2_Sensors_Servos) over USB serial. No GUI, no ROS.

It reuses the exact protocol and serial-link code of the ROS package (ros2_ws/src/rover_control), so the arm
behaves the same here as through `mechanism_bridge`:
  * the board is found by asking each port who it is (HELLO,1 -> ESP32_MECHANISM);
  * JOINTS / SPEED / HOLD / RELAX share one sequence number that must keep increasing, so it is
    continued from the number the board reports in its ARM line;
  * the firmware refuses every move until LIMITS_CONFIRMED = true is flashed (NACKJ,LIMITS_NOT_CONFIRMED);
  * the first JOINTS makes the servos attach and jump to the firmware HOME_DEG pose.
"""
import os
import queue
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
for _path in (os.path.join(HERE, '..', 'ros2_ws', 'src', 'rover_control'),):
    if os.path.isdir(_path) and _path not in sys.path:
        sys.path.insert(0, _path)

from rover_control import protocol as P                                       # noqa: E402
from rover_control.serial_link import CONNECTED, DISCONNECTED, SerialLink      # noqa: E402

import arm_motion                                                              # noqa: E402

LIMITS_HINT = ('the firmware refuses to move the arm (LIMITS_NOT_CONFIRMED). Set LIMITS_CONFIRMED = true in '
               'ESP32_2_Sensors_Servos.ino after checking the angle tables, then flash again')


class ArmController:
    def __init__(self, cfg, port='auto', opener=None, port_lister=None):
        self.cfg = cfg
        kw = {}
        if opener is not None:
            kw['opener'] = opener
        if port_lister is not None:
            kw['port_lister'] = port_lister
        self.link = SerialLink(port, 115200, ident=P.MECH_IDENT, **kw)
        self.speed_dps = float(cfg.get('max_speed_dps', 60))
        self.lock = threading.RLock()
        self.seq = 0
        self.nacks = {}
        self.armed = False
        self.state = ''
        self.angles = None              # 5 angles reported by the board (deg)
        self.target = None              # 5 angles last commanded
        self.limits_refused = False
        self.volts = None
        self.currents = None            # left, right, total, arm  (A)
        self.ovl_count = 0
        self.ovl_text = ''
        self._stop = threading.Event()
        self._thread = None

    # ------------------------------------------------------------ lifecycle

    def start(self):
        self.link.start()
        if self._thread is None:
            self._thread = threading.Thread(target=self._pump, name='arm-pump', daemon=True)
            self._thread.start()

    def close(self):
        try:
            if self.armed and self.link.connected:
                self._send(P.cmd_hold)           # leave the arm holding, not limp
        finally:
            self._stop.set()
            if self._thread:
                self._thread.join(timeout=1.0)
            self.link.close()

    # ------------------------------------------------------------ board -> host

    def _pump(self):
        while not self._stop.is_set():
            try:
                _stamp, line = self.link.rx.get(timeout=0.05)
            except queue.Empty:
                continue
            with self.lock:
                self._handle(line)

    def _handle(self, line):
        if line == CONNECTED:
            self.limits_refused = False
        elif line == DISCONNECTED:
            self.armed = False
            self.angles = self.target = None
            self.state = ''
        elif line.startswith('ARM,'):
            parsed = P.parse_arm(line)
            if parsed:
                jseq, state, angles = parsed
                self.seq = max(self.seq, jseq)
                self.state = state
                self.angles = list(angles)
                if state == P.ARM_RELAXED:
                    self.armed = False
        elif line.startswith('CUR,'):
            cur = P.parse_cur(line)
            if cur:
                self.volts = cur['volts']
                self.currents = [cur['left_a'], cur['right_a'], cur['total_a'], cur['arm_a']]
        elif line.startswith('NACKJ,'):
            parsed = P.parse_nackj(line)
            if parsed:
                self.nacks[parsed[0]] = parsed[1]
                if len(self.nacks) > 50:
                    self.nacks.pop(next(iter(self.nacks)))
                if parsed[1] == 'LIMITS_NOT_CONFIRMED':
                    self.limits_refused = True
                    self.armed = False
        elif line.startswith('OVL,'):
            parsed = P.parse_ovl(line)
            if parsed:
                self.ovl_count += 1
                self.ovl_text = '%s %.2f A' % parsed

    # ------------------------------------------------------------ host -> board

    def _send(self, builder, *args):
        with self.lock:
            self.seq = (self.seq + 1) & 0x7FFFFFFF
            seq = self.seq
        return seq if self.link.send(builder(seq, *args)) else None

    @property
    def connected(self):
        return self.link.connected and self.angles is not None

    @property
    def attached(self):
        return self.state in P.ARM_ATTACHED_STATES

    def snapshot(self):
        with self.lock:
            return {
                'link_connected': self.link.connected, 'connected': self.connected, 'port': self.link.port,
                'last_error': self.link.last_error, 'state': self.state or '--',
                'armed': bool(self.armed and self.attached), 'limits_refused': self.limits_refused,
                'angles': list(self.angles) if self.angles else None, 'volts': self.volts,
                'currents': list(self.currents) if self.currents else None,
                'ovl_count': self.ovl_count, 'ovl_text': self.ovl_text,
            }

    def _clamp5(self, values):
        mn, mx = self.cfg['min_deg'], self.cfg['max_deg']
        out = []
        for i, v in enumerate(values):
            lo, hi = (mn[i], mx[i]) if i < 4 else (0.0, 180.0)
            out.append(max(lo, min(hi, float(v))))
        return out

    def _wait(self, seq, done, timeout):
        end = time.monotonic() + timeout
        while True:
            with self.lock:
                code = self.nacks.pop(seq, None)
                finished = done()
            if code is not None:
                if code == 'LIMITS_NOT_CONFIRMED':
                    return False, LIMITS_HINT
                return False, 'the board refused the move: %s' % code
            if finished:
                return True, 'ok'
            if time.monotonic() >= end:
                return False, 'the board did not react (state %s)' % (self.state or 'unknown')
            time.sleep(0.02)

    # ------------------------------------------------------------ commands

    def enable(self, timeout=1.5):
        """Arm the servos and send the arm to the home pose. Returns (ok, message).

        The servos first attach holding the pose the board reports (HOME right after power-up, where they are
        written at once; the last pose after a release), then move to `home_deg` at the speed limit."""
        with self.lock:
            if not self.link.connected:
                return False, 'ESP32 #2 is not connected'
            if self.angles is None:
                return False, 'connected, but no ARM data from the board yet'
            start = self._clamp5(self.angles)
        seq = self._send(P.cmd_joints, start)
        if seq is None:
            return False, 'ESP32 #2 is not connected'
        ok, text = self._wait(seq, lambda: self.attached, timeout)
        with self.lock:
            self.armed = ok
            self.target = start if ok else None
        if ok:
            self._send(P.cmd_speed, self.speed_dps)
            self.send_pose(self.cfg['home_deg'])
            return True, 'arm enabled, moving to the home pose'
        return False, text

    def set_speed(self, dps):
        self.speed_dps = max(5.0, min(120.0, float(dps)))
        if self.armed:
            self._send(P.cmd_speed, self.speed_dps)

    def send_pose(self, four):
        """Move to `four` = (yaw, shoulder, elbow, scoop). The spare 5th servo is left where it is."""
        with self.lock:
            if not (self.armed and self.attached) or self.angles is None:
                return False
            spare = self.target[4] if self.target else self.angles[4]
            full = self._clamp5(list(four) + [spare])
            self.target = full
        return self._send(P.cmd_joints, full) is not None

    def set_gate(self, deg):
        """Move only the gate (the 5th, 180-degree servo). The four arm joints keep their target."""
        with self.lock:
            if not (self.armed and self.attached) or self.angles is None:
                return False
            full = self._clamp5(list((self.target or self.angles)[:4]) + [deg])
            self.target = full
        return self._send(P.cmd_joints, full) is not None

    def wait_at(self, four, tolerance=1.0, timeout=20.0):
        """Wait until the four arm servos report `four` (within `tolerance` degrees). True if they got there."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                angles = self.angles
            if angles and all(abs(a - b) <= tolerance for a, b in zip(angles[:4], four)):
                return True
            time.sleep(0.05)
        return False

    def hold(self):
        with self.lock:
            if self.angles:
                self.target = list(self.angles)
        return self._send(P.cmd_hold) is not None

    def relax(self):
        with self.lock:
            self.armed = False
            self.target = None
        return self._send(P.cmd_relax) is not None


def play_motion(ctl, start, instants, stop_event, progress=None, rate_hz=20.0):
    """Run `instants` from the pose `start` with linear timing. Returns True if it ran to the end.

    The host paces the motion (one JOINTS line per tick); the board's own speed limit still applies, so a
    segment that asks for more than the board allows simply lags behind. Ctrl-C / stop_event -> HOLD.
    """
    total = arm_motion.total_time(instants)
    t0 = time.monotonic()
    period = 1.0 / rate_hz
    n = 0
    while True:
        t = time.monotonic() - t0
        if stop_event.is_set():
            ctl.hold()
            return False
        pose = arm_motion.sample(start, instants, t)
        if not ctl.send_pose(pose):
            ctl.hold()
            return False
        if progress:
            progress(min(t, total), total, pose, arm_motion.current_step(instants, t))
        if t >= total:
            break
        n += 1
        time.sleep(max(0.0, t0 + n * period - time.monotonic()))
    ctl.send_pose(instants[-1].angles)          # land exactly on the last instant
    if progress:
        progress(total, total, instants[-1].angles, len(instants))
    return True
