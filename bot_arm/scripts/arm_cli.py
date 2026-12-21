#!/usr/bin/env python3
"""
Command the arm servos (servo_driver.py must be running: bot_arm arm.launch.py).
Angles are JOINT degrees, URDF zero and sign. Joint names may be shortened:
yaw, shoulder, elbow, wrist.

  arm_cli.py zero                       all four to 0 (the CAD pose)
  arm_cli.py pose <name>                a pose from servos.yaml / calibration.yaml
  arm_cli.py set shoulder 30 elbow -45  absolute angles
  arm_cli.py jog wrist -5               relative to the current angle
  arm_cli.py relax                      pulses off (servos limp; loaded arm falls)
  arm_cli.py status                     angles + pulse widths now
  arm_cli.py list                       limits, trims, directions, poses
  arm_cli.py trim elbow 2.5             shift elbow's zero by +2.5 deg (adds up;
                                        --set to give the absolute trim) and save
  arm_cli.py flip shoulder              reverse a servo's direction and save
  arm_cli.py save-pose dig              store the current angles as pose "dig"
  arm_cli.py check stow                 offline (no driver, nothing moves): holding
  arm_cli.py check shoulder 30 elbow 60 torque, height, reach, collisions of a pose
"""
import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String

import servo_lib


def joint(name):
    full = name if name.startswith('arm_') else 'arm_' + name
    if full not in servo_lib.ARM_JOINTS:
        sys.exit(f'unknown joint {name!r}; use one of {servo_lib.ARM_JOINTS}')
    return full


class Cli(Node):
    def __init__(self):
        super().__init__('arm_cli')
        self.pubs = {
            'cmd': self.create_publisher(JointState, '/arm/command', 10),
            'pose': self.create_publisher(String, '/arm/pose', 10),
            'relax': self.create_publisher(Bool, '/arm/relax', 10),
            'reload': self.create_publisher(Empty, '/arm/reload', 10),
        }
        self.status = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/arm/status', self.on_status, qos)

    def on_status(self, msg):
        self.status = json.loads(msg.data)

    def wait_driver(self, timeout=5.0):
        end = time.time() + timeout
        while time.time() < end:
            if self.pubs['cmd'].get_subscription_count() and self.status is not None:
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        sys.exit('servo_driver not running (ros2 launch bot_arm arm.launch.py)')

    def send(self, key, msg):
        self.pubs[key].publish(msg)
        for _ in range(3):                 # let it go out before exiting
            rclpy.spin_once(self, timeout_sec=0.05)

    def fresh_status(self):
        self.status = None
        end = time.time() + 2.0
        while self.status is None and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.status or {}

    def set_deg(self, degs):
        import math
        m = JointState()
        m.name = list(degs)
        m.position = [math.radians(v) for v in degs.values()]
        self.send('cmd', m)


def check(args):
    import math
    import os
    import arm_model
    cfg = servo_lib.load_config()
    if len(args) == 1:
        if args[0] not in cfg.get('poses', {}):
            sys.exit(f'unknown pose {args[0]!r}; have {sorted(cfg.get("poses", {}))}')
        degs = {k: float(v) for k, v in cfg['poses'][args[0]].items()}
    elif args and len(args) % 2 == 0:
        degs = {joint(j): float(v) for j, v in zip(args[::2], args[1::2])}
    else:
        sys.exit('usage: check <pose> | check <joint> <deg> [...]  (missing joints = 0)')
    share = os.path.dirname(os.path.realpath(servo_lib.default_config_dir()))
    m = arm_model.ArmModel(os.path.join(share, 'urdf', 'bot.urdf'), os.path.join(share, 'meshes'))
    dig = float(cfg.get('safety', {}).get('dig_depth', 0.05))
    q = {j: math.radians(degs.get(j, 0.0)) for j in m.arm_joints}
    c = m.check(q, dig_depth=dig)
    print('pose  ', {j: degs.get(j, 0.0) for j in m.arm_joints})
    for j, t in c['torque'].items():
        r = cfg['servo_objs'][j].torque_rating
        print(f'  {j:13s} holding {t:6.1f} kg*cm' + (f'  ({100 * t / r:.0f}% of {r:g})' if r else ''))
    print(f'  top of arm {c["height"]:.2f} m above the ground, reach {c["reach"]:.2f} m from the centre')
    print('  contacts:', ', '.join(c['hits']) or 'none')
    if c['below_ground']:
        print(f'  more than {dig:g} m below the ground:', ', '.join(c['below_ground']))
    bad = m.check_path({j: 0.0 for j in m.arm_joints}, q, dig_depth=dig)
    print('  ramp from zero:', 'clear' if not bad else
          'BLOCKED at ' + ' '.join(f'{j[4:]} {math.degrees(v):.0f}' for j, v in bad[0].items()))
    print('  (torques from the URDF masses)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['zero', 'pose', 'set', 'jog', 'relax', 'status', 'list',
                                    'trim', 'flip', 'save-pose', 'check'])
    ap.add_argument('args', nargs='*')
    ap.add_argument('--set', action='store_true', help='trim: absolute instead of adding')
    a = ap.parse_args()

    if a.cmd == 'list':
        cfg = servo_lib.load_config()
        for n, s in cfg['servo_objs'].items():
            print(f'{n:13s} ch {s.channel:2d}  dir {s.direction:+d}  trim {s.trim:+6.1f}  '
                  f'limits {s.min_deg:+.0f}..{s.max_deg:+.0f} deg  '
                  f'zero = {s.to_us(0)} us  ({s.min_us:g}..{s.max_us:g} us / {s.range:g} deg)')
        print('poses:')
        for n, p in cfg.get('poses', {}).items():
            print(f'  {n}: {p}')
        print('calibration file:', servo_lib.calib_path(servo_lib.default_config_dir()))
        return

    if a.cmd == 'check':
        check(a.args)
        return

    rclpy.init()
    cli = Cli()
    cli.wait_driver()
    try:
        if a.cmd == 'zero':
            cli.send('pose', String(data='zero'))
        elif a.cmd == 'pose':
            if len(a.args) != 1:
                sys.exit('usage: pose <name>')
            cli.send('pose', String(data=a.args[0]))
        elif a.cmd in ('set', 'jog'):
            if not a.args or len(a.args) % 2:
                sys.exit(f'usage: {a.cmd} <joint> <deg> [<joint> <deg> ...]')
            degs = {joint(j): float(v) for j, v in zip(a.args[::2], a.args[1::2])}
            if a.cmd == 'jog':
                cur = cli.fresh_status().get('target', {})
                missing = [j for j in degs if j not in cur]
                if missing:
                    sys.exit(f'{missing}: position unknown, use set or zero first')
                degs = {j: cur[j] + d for j, d in degs.items()}
            cli.set_deg(degs)
        elif a.cmd == 'relax':
            cli.send('relax', Bool(data=True))
        elif a.cmd == 'status':
            st = cli.fresh_status()
            print(json.dumps(st, indent=1))
        elif a.cmd in ('trim', 'flip'):
            want = 2 if a.cmd == 'trim' else 1
            if len(a.args) != want:
                sys.exit('usage: trim <joint> <deg>  |  flip <joint>')
            j = joint(a.args[0])
            cal = servo_lib.load_calibration()
            cfg = servo_lib.load_config()
            s = cfg['servo_objs'][j]
            entry = cal['servos'].setdefault(j, {})
            if a.cmd == 'trim':
                v = float(a.args[1])
                entry['trim_deg'] = round(v if a.set else s.trim + v, 2)
                print(f'{j}: trim {s.trim:+.2f} -> {entry["trim_deg"]:+.2f} deg')
            else:
                entry['direction'] = -s.direction
                print(f'{j}: direction {s.direction:+d} -> {entry["direction"]:+d}')
            print('saved', servo_lib.save_calibration(cal))
            cli.send('reload', Empty())
        elif a.cmd == 'save-pose':
            if len(a.args) != 1:
                sys.exit('usage: save-pose <name>')
            cur = cli.fresh_status().get('target', {})
            if not cur:
                sys.exit('no angles commanded yet')
            cal = servo_lib.load_calibration()
            cal['poses'][a.args[0]] = {k: round(v, 1) for k, v in cur.items()}
            print(f'pose {a.args[0]} = {cal["poses"][a.args[0]]}')
            print('saved', servo_lib.save_calibration(cal))
            cli.send('reload', Empty())
    finally:
        cli.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
