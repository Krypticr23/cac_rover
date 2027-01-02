#!/usr/bin/env python3
"""
Plays the team's RECORDED arm motions for the autonomous mission, with the team's own code:
ArmController and play_motion from caterpillar_arm/Arm_GUI (Caterpillar_2027, branch arm), the
same link and the same CSV files their arm window plays. No poses of ours.

  subscribes  /arm/motion       std_msgs/String   '<n> <name>': play motions/<name>.csv once;
                                                  n is the caller's number, echoed in the status
              /hopper/gate_cmd  std_msgs/Float64  > 0.01 open, else closed (gate servo, GPIO27),
                                                  once gate_open / gate_closed are given
  publishes   /arm/status       std_msgs/String   JSON: n, name, state (running|done|failed), error, board
              /joint_states                       the board's reported angles, for the URDF

  parameters  port          the ARM board (/dev/serial/by-id/...)
              motions_dir   default caterpillar_arm/Arm_GUI/motions
              gate_open, gate_closed   servo degrees 0..180; -1 = not set: the gate is not moved
              sim           true: the team's simulated board, its angles sent to Gazebo

THE ARM JUMPS at the first motion after power-up: the sketch puts all servos at its home
(straight out to the robot's RIGHT, yaw 135) at once. Nothing moves before that first motion.

Yaw: 135 = right, 225 = front. arm_config.json calls 135 'straight ahead', but 'Scoop 1' digs at
224 and 'Dumping' ends at 152: through the robot's CAD that is a dig 0.38-0.61 m in front of it
and a dump over the hopper, and nonsense the other way round (2027-01-02).
"""
import json
import math
import os
import sys
import threading
import time

HERE = os.path.dirname(os.path.realpath(__file__))
GUI = None
for _d in (os.path.join(HERE, '..', 'caterpillar_arm', 'Arm_GUI'),):
    if os.path.isdir(_d):
        GUI = os.path.normpath(_d)
        sys.path.insert(0, GUI)
if GUI is None:
    sys.exit('arm_motions: caterpillar_arm/Arm_GUI not found next to scripts/')

import rclpy                                             # noqa: E402
from rclpy.node import Node                              # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile       # noqa: E402
from sensor_msgs.msg import JointState                   # noqa: E402
from std_msgs.msg import Float64, String                 # noqa: E402

import arm_kinematics                                    # noqa: E402
import arm_link                                          # noqa: E402
import arm_motion                                        # noqa: E402

JOINTS = ('arm_yaw', 'arm_shoulder', 'arm_elbow', 'arm_wrist')
OTHER_JOINTS = ['wheel_front_left', 'wheel_front_right', 'wheel_rear_left', 'wheel_rear_right', 'gate_slide']


def urdf_deg(a):
    """Board servo degrees (yaw, shoulder, elbow, scoop) -> URDF joint degrees."""
    return a[0] - 135.0, 135.0 - a[1], 200.0 - a[2], a[3] - 135.0


class SimTime:
    """The time module for the team's code, on the simulation's clock."""

    def __init__(self, node):
        self.node = node

    def monotonic(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    time = monotonic

    def sleep(self, s):
        end = self.monotonic() + s
        while self.monotonic() < end and rclpy.ok():
            time.sleep(0.002)


class ArmMotions(Node):
    def __init__(self):
        super().__init__('arm_motions')
        p = lambda n, d: self.declare_parameter(n, d).value      # noqa: E731
        port, self.dir = p('port', ''), p('motions_dir', '') or os.path.join(GUI, 'motions')
        self.gate_deg = {True: float(p('gate_open', -1.0)), False: float(p('gate_closed', -1.0))}
        self.sim = bool(p('sim', False))
        self.cfg = arm_kinematics.load_config()
        self.st = {'n': -1, 'name': '', 'state': '', 'error': ''}
        self.gate_open = None
        self.busy = threading.Lock()
        self.stop = threading.Event()
        kw = {}
        if self.sim:
            import arm_sim
            arm_sim.time = arm_link.time = SimTime(self)
            self.board = arm_sim.SimArmBoard()
            kw, port = arm_sim.sim_link_kwargs(self.board), 'auto'
            self.cmd = [self.create_publisher(Float64, f'/arm/{j}/cmd', 10) for j in JOINTS]
        elif not port:
            sys.exit('arm_motions: give port:= the ARM board (ls /dev/serial/by-id)')
        self.ctl = arm_link.ArmController(self.cfg, port=port, **kw)
        self.js = None if self.sim else self.create_publisher(JointState, '/joint_states', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, '/arm/status', latched)
        self.create_subscription(String, '/arm/motion', self.on_motion, 10)
        self.create_subscription(Float64, '/hopper/gate_cmd', self.on_gate, 10)
        self.create_timer(0.05, self.joints)
        self.create_timer(0.25, self.status)
        self.ctl.start()

    def status(self):
        s = self.ctl.snapshot()
        err = self.st['error']
        if not err and not s['connected']:
            err = f'arm board not connected: {s["last_error"] or "no answer"}'
        self.pub.publish(String(data=json.dumps({
            **self.st, 'error': err, 'connected': s['connected'],
            'gate_set': min(self.gate_deg.values()) >= 0,
            'board': {'state': s['state'], 'deg': s['angles'], 'volts': s['volts']}})))

    def joints(self):
        a = self.ctl.angles
        if self.sim:
            if a and self.ctl.attached:
                for pub, v in zip(self.cmd, urdf_deg(a)):
                    pub.publish(Float64(data=math.radians(max(-135.0, min(135.0, v)))))
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(JOINTS) + OTHER_JOINTS
        js.position = [math.radians(v) for v in urdf_deg(a or self.cfg['home_deg'])] + [0.0] * len(OTHER_JOINTS)
        self.js.publish(js)

    def on_gate(self, m):
        is_open = m.data > 0.01
        if is_open == self.gate_open or not self.ctl.armed:
            return
        self.gate_open = is_open
        if self.gate_deg[is_open] < 0:
            self.get_logger().warn('gate angles not set (gate_open, gate_closed): the gate is not moved')
        else:
            self.ctl.set_gate(self.gate_deg[is_open])

    def on_motion(self, m):
        n, _, name = m.data.partition(' ')
        if int(n) == self.st['n']:
            return                       # resent
        if not self.busy.acquire(blocking=False):
            return                       # the caller resends until its number is taken
        self.st = {'n': int(n), 'name': name, 'state': 'running', 'error': ''}
        threading.Thread(target=self.play, args=(name,), daemon=True).start()

    def play(self, name):
        try:
            err = self._play(name)
        except Exception as e:           # noqa: BLE001  a bad file, a lost port
            err = str(e)
        finally:
            self.busy.release()
        if err:
            err = f'arm board or motion failed in {name!r}: {err}'
            self.get_logger().error(err)
        self.st = {**self.st, 'state': 'failed' if err else 'done', 'error': err}
        self.status()

    def _play(self, name):
        """'' or what went wrong. The same steps as the team's arm_player.py."""
        c = self.ctl
        steps = arm_motion.load_csv(os.path.join(self.dir, name + '.csv'), self.cfg['min_deg'], self.cfg['max_deg'])
        if not c.armed:
            self.get_logger().warn('enabling the arm: it goes straight out to the RIGHT first')
            ok, text = c.enable()
            if not ok:
                return text
            if not c.wait_at(self.cfg['home_deg']):
                c.hold()
                return 'home not reached'
        start = tuple(c.snapshot()['angles'][:4])
        if not arm_link.play_motion(c, start, steps, self.stop):
            return 'stopped (board lost or refused)'
        if not c.wait_at(steps[-1].angles):      # the board's speed limit lets it lag the recording
            return f'end not reached, board at {c.snapshot()["angles"]}'
        return ''


def main():
    rclpy.init()
    n = ArmMotions()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.stop.set()                     # play_motion holds the arm where it is
        time.sleep(0.1)
        n.ctl.close()


if __name__ == '__main__':
    main()
