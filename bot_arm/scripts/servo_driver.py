#!/usr/bin/env python3
"""
Drives the arm's 270-degree servos from ROS 2 (bot_arm/arm.launch.py starts it).

  subscribes  /arm/command  sensor_msgs/JointState  name[] + position[] in RADIANS
                                                    (URDF angles; partial lists ok)
              /arm/pose     std_msgs/String         named pose from servos.yaml /
                                                    calibration.yaml, e.g. "zero"
              /arm/relax    std_msgs/Bool           true = stop the pulses (servos go
                                                    limp; the arm FALLS if loaded)
              /arm/reload   std_msgs/Empty          re-read the config (after a trim)
  publishes   /joint_states sensor_msgs/JointState  the COMMANDED angles (hobby
                                                    servos report nothing back);
                                                    not with backend gazebo, where
                                                    Gazebo publishes the real ones
              /arm/status   std_msgs/String         JSON: angles, pulses, enabled

  parameters  backend      none|serial|pca9685|gazebo  (default from servos.yaml);
                           gazebo = cac_sim model:=cac_bot arm:=servo: joint
                           radians on /arm/<joint>/cmd, and the start angles are
                           read from Gazebo's /joint_states (no first-command jump)
              config_dir   folder with servos.yaml + calibration.yaml
              port         serial device (overrides servos.yaml)
              start_pose   pose to go to at start; '' (default) = send nothing,
                           servos stay limp until the first command

Every move is ramped at max_speed_dps, EXCEPT the first command a servo gets:
the driver cannot know where a servo is, so it jumps there. Hold the arm near
that pose (or start with start_pose:=zero with the arm already near zero).
"""
import json
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64, String

import servo_lib

try:
    import arm_model
except ImportError:  # numpy missing
    arm_model = None

OTHER_JOINTS = ['wheel_front_left', 'wheel_front_right', 'wheel_rear_left', 'wheel_rear_right',
                'gate_slide']


class GazeboBackend:
    """Simulated servos (cac_sim cac_bot arm:=servo): the joint angle in radians
    to each gz JointPositionController on /arm/<joint>/cmd."""
    def __init__(self, node, names):
        self.pubs = {n: node.create_publisher(Float64, f'/arm/{n}/cmd', 10) for n in names}

    def write_joint(self, name, rad):
        self.pubs[name].publish(Float64(data=float(rad)))

    def write(self, channel, us):
        pass

    def off(self, channel):
        pass

    def close(self):
        pass


class ServoDriver(Node):
    def __init__(self):
        super().__init__('servo_driver')
        self.config_dir = self.declare_parameter('config_dir', servo_lib.default_config_dir()).value
        self.cfg = servo_lib.load_config(self.config_dir)
        backend = self.declare_parameter('backend', str(self.cfg.get('backend', 'none'))).value
        start_pose = self.declare_parameter('start_pose', '').value
        port = self.declare_parameter('port', '').value
        if port:
            self.cfg['serial']['port'] = port
        self.servos = self.cfg['servo_objs']
        self.safety = self.cfg.get('safety', {})
        self.target = {}     # joint -> deg
        self.current = {}    # joint -> deg (what was last sent)
        self.sent_us = {}
        self.enabled = False
        self.last_error = ''
        self.model = None
        if arm_model is not None:
            share = os.path.dirname(os.path.realpath(self.config_dir))
            try:
                self.model = arm_model.ArmModel(os.path.join(share, 'urdf', 'bot.urdf'),
                                                os.path.join(share, 'meshes'))
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'arm model not loaded, NO collision checks: {e}')
        else:
            self.get_logger().error('numpy missing: NO collision checks')
        self.sim = backend == 'gazebo'
        self.measured = {}
        if self.sim:
            self.backend = GazeboBackend(self, list(self.servos))
        else:
            self.backend = servo_lib.BACKENDS[backend](self.cfg, self.get_logger().info)
        self.get_logger().info(f'backend={backend} servos={list(self.servos)} '
                               f'config={self.config_dir}')

        self.create_subscription(JointState, '/arm/command', self.on_command, 10)
        self.create_subscription(String, '/arm/pose', self.on_pose, 10)
        self.create_subscription(Bool, '/arm/relax', self.on_relax, 10)
        self.create_subscription(Empty, '/arm/reload', self.on_reload, 10)
        if self.sim:
            self.js_pub = None
            self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        else:
            self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/arm/status', latched)
        self.dt = 1.0 / float(self.cfg.get('rate_hz', 50))
        self.create_timer(self.dt, self.tick)
        self.create_timer(0.5, self.publish_status)
        if start_pose:
            self.go_pose(start_pose)

    # ------------------------------------------------------------ inputs
    def set_targets(self, degs, source):
        new = {}
        for name, deg in degs.items():
            s = self.servos.get(name)
            if s is None:
                continue
            c = s.clamp(deg)
            if abs(c - deg) > 0.05:
                self.get_logger().warn(f'{source}: {name} {deg:.1f} deg clamped to {c:.1f} '
                                       f'(limits {s.min_deg:g}..{s.max_deg:g})')
            new[name] = c
        if not new:
            return
        err = self.check_move(new)
        if err:
            self.last_error = f'{source}: REFUSED, {err}'
            self.get_logger().error(self.last_error)
            return
        self.last_error = ''
        for name, c in new.items():
            if name not in self.current:
                self.get_logger().warn(f'{name}: first command, jumping to {c:.1f} deg (no ramp)')
                self.current[name] = c
            elif self.sim and not self.enabled:
                # start the ramp from where Gazebo says the joint is
                self.current[name] = self.measured.get(name, self.current[name])
            self.target[name] = c
        self.enabled = True

    def check_move(self, new):
        """None if the move is safe, else why not. Checks the path the ramp takes
        (from where the servos are now) against the chassis, the wheels, the gate,
        the ground and the arm itself; warns about servo torque and height."""
        if self.model is None or not self.safety.get('collision_check', True):
            return None
        goal = {**self.target, **new}
        # joints never commanded (limp) are taken as 0 deg: their real angle is unknown
        q_to = {j: math.radians(goal.get(j, 0.0)) for j in self.model.arm_joints}
        q_from = {j: math.radians(self.current[j]) if j in self.current else q_to[j]
                  for j in self.model.arm_joints}
        dig = float(self.safety.get('dig_depth', 0.05))
        bad = self.model.check_path(q_from, q_to, dig_depth=dig)
        if bad:
            q, c = bad
            where = ' '.join(f'{j[4:]} {math.degrees(v):.0f}' for j, v in q.items())
            what = []
            if c['hits']:
                what.append('contact: ' + ', '.join(c['hits']))
            if c['below_ground']:
                what.append(f'more than {dig:g} m below the ground: ' + ', '.join(c['below_ground']))
            return f'{"; ".join(what)} at ({where} deg)'
        c = self.model.check(q_to, dig_depth=dig)
        hmax = float(self.safety.get('height_warn', 0.75))
        if c['height'] > hmax:
            self.get_logger().warn(f'arm top {c["height"]:.2f} m above the ground (> {hmax:g} m)')
        self.torque_warn(c['torque'])
        return None

    def torque_warn(self, torque):
        frac = float(self.safety.get('torque_warn_fraction', 0.7))
        for j, t in torque.items():
            rating = self.servos[j].torque_rating if j in self.servos else None
            if rating and t > frac * rating:
                self.get_logger().warn(f'{j}: holding this pose needs {t:.0f} kg*cm, '
                                       f'{100 * t / rating:.0f}% of the servo\'s {rating:g} kg*cm')

    def on_joint_states(self, msg):
        """Gazebo only: the real joint angles. Seeds the ramp's start for any
        joint the driver has not commanded yet."""
        for n, p in zip(msg.name, msg.position):
            if n in self.servos:
                self.measured[n] = math.degrees(p)
                if n not in self.current:
                    self.current[n] = self.target[n] = self.measured[n]

    def on_command(self, msg):
        degs = {n: math.degrees(p) for n, p in zip(msg.name, msg.position)}
        self.set_targets(degs, '/arm/command')

    def go_pose(self, name):
        poses = self.cfg.get('poses', {})
        if name not in poses:
            self.last_error = f'pose {name}: REFUSED, unknown pose; have {sorted(poses)}'
            self.get_logger().error(self.last_error)
            return
        self.get_logger().info(f'pose {name}: {poses[name]}')
        self.set_targets({k: float(v) for k, v in poses[name].items()}, f'pose {name}')

    def on_pose(self, msg):
        self.go_pose(msg.data.strip())

    def on_relax(self, msg):
        if msg.data and self.sim:
            self.get_logger().warn('relax is not simulated (the gz controllers keep holding)')
            return
        if msg.data:
            self.enabled = False
            for s in self.servos.values():
                self.backend.off(s.channel)
            self.sent_us.clear()
            self.current.clear()      # position unknown once limp
            self.target.clear()
            self.get_logger().warn('relaxed: pulses off')

    def on_reload(self, _msg):
        self.cfg = servo_lib.load_config(self.config_dir)
        self.servos = self.cfg['servo_objs']
        self.safety = self.cfg.get('safety', {})
        self.sent_us.clear()          # resend with the new trims
        self.get_logger().info('config reloaded')

    # ------------------------------------------------------------ output
    def tick(self):
        if self.enabled:
            step = float(self.cfg.get('max_speed_dps', 60)) * self.dt
            for name, tgt in self.target.items():
                cur = self.current[name]
                if step > 0:
                    cur += max(-step, min(step, tgt - cur))
                else:
                    cur = tgt
                self.current[name] = cur
                s = self.servos[name]
                us = s.to_us(cur)
                if self.sent_us.get(name) != us:
                    if self.sim:
                        self.backend.write_joint(name, math.radians(cur))
                    else:
                        self.backend.write(s.channel, us)
                    self.sent_us[name] = us
        if self.js_pub is None:
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(self.servos) + OTHER_JOINTS
        js.position = [math.radians(self.current.get(n, 0.0)) for n in self.servos] + \
            [0.0] * len(OTHER_JOINTS)
        self.js_pub.publish(js)

    def publish_status(self):
        st = {'enabled': self.enabled,
              'deg': {n: round(v, 1) for n, v in self.current.items()},
              'target': {n: round(v, 1) for n, v in self.target.items()},
              'us': dict(self.sent_us),
              'error': self.last_error}
        if self.sim:
            st['measured'] = {n: round(v, 1) for n, v in self.measured.items()}
        if self.model is not None and self.current:
            q = {j: math.radians(v) for j, v in self.current.items()}
            st['torque_kgcm'] = {j: round(v, 1) for j, v in self.model.torque(q).items()}
        self.status_pub.publish(String(data=json.dumps(st)))

    def shutdown(self):
        # Keep holding on shutdown? A hobby servo holds its last pulse only while
        # it gets pulses; the ESP32 keeps sending, the PCA9685 keeps running.
        self.backend.close()


def main():
    rclpy.init()
    node = ServoDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
