#!/usr/bin/env python3
"""
Does the arm driver talk to the arm board correctly? No arm needed, about 45 s, PASS / FAIL.

    python3 scripts/arm_bridge_check.py

Runs bot_arm's servo_driver (backend esp32_arm) against the team's SIMULATED arm board
(caterpillar_arm/Arm_GUI/arm_sim.py) over a pseudo serial port: every pose change of the dig
cycle, the gate, a silent board and a board restart. Own ROS domain, no real port opened.
It cannot tell whether a joint turns the right way on the real arm: bot_arm/README.md.
"""
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
import tty

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(REPO, 'caterpillar_arm', 'Arm_GUI'))


def bot_arm_dir():
    for d in (os.path.join(REPO, 'bot_arm'), os.path.expanduser('~/cac_ws/src/bot_arm')):
        if os.path.isdir(d):
            return d
    sys.exit('bot_arm not found')


class Board:
    """SimArmBoard behind a pty, with a log of the JOINTS it got and a mute switch."""

    def __init__(self, ident='ESP32_MECHANISM'):
        from arm_sim import SimArmBoard
        self.new, self.sim, self.ident = SimArmBoard, SimArmBoard(), ident
        self.mute, self.joints, self.run = False, [], True
        self.fd, slave = os.openpty()
        tty.setraw(slave)
        tty.setraw(self.fd)
        self.port = os.ttyname(slave)
        self.slave = slave
        os.set_blocking(self.fd, False)
        threading.Thread(target=self.loop, daemon=True).start()

    def restart(self):
        self.sim, self.joints = self.new(), []

    def loop(self):
        buf = b''
        while self.run:
            try:
                buf += os.read(self.fd, 4096)
            except BlockingIOError:
                pass
            *lines, buf = buf.split(b'\n')
            for ln in lines:
                if ln.startswith(b'JOINTS'):
                    self.joints.append([int(v) / 10 for v in ln.split(b',')[2:]])
                self.sim.write(ln + b'\n')
            self.sim.tick()
            out, self.sim.out = self.sim.out, b''
            if out and not self.mute:
                try:
                    os.write(self.fd, out.replace(b'ESP32_MECHANISM', self.ident.encode()))
                except BlockingIOError:
                    pass
            time.sleep(0.005)


def main():
    os.environ['ROS_DOMAIN_ID'] = '96'
    os.environ['BOT_ARM_PROFILE'] = 'esp32_arm'
    bot = bot_arm_dir()
    sys.path.insert(0, os.path.join(bot, 'scripts'))
    import rclpy
    import servo_lib
    import yaml
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Float64, String
    fails, procs = [], []

    def check(name, ok, text):
        print(f'{"PASS" if ok else "FAIL"}  {name:16} {text}', flush=True)
        if not ok:
            fails.append(name)

    def driver(board, conf):
        p = subprocess.Popen([sys.executable, os.path.join(bot, 'scripts', 'servo_driver.py'), '--ros-args',
                              '-p', 'backend:=esp32_arm', '-p', f'port:={board.port}', '-p', f'config_dir:={conf}'],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        procs.append(p)
        return p

    # a config copy with gate angles filled in, so the gate can be tested
    tmp = tempfile.mkdtemp()
    conf = os.path.join(tmp, 'config')
    os.mkdir(conf)
    for f in ('urdf', 'meshes'):
        os.symlink(os.path.join(bot, f), os.path.join(tmp, f))
    for f in ('servos.yaml', 'calibration.yaml', 'profile_esp32_arm.yaml'):
        with open(os.path.join(bot, 'config', f)) as src:
            d = yaml.safe_load(src)
        if f.startswith('profile'):
            d['esp32_arm']['gate'] = {'closed_deg': 20, 'open_deg': 110}
        with open(os.path.join(conf, f), 'w') as dst:
            yaml.safe_dump(d, dst)

    rclpy.init()
    n = rclpy.create_node('arm_bridge_check')
    st = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(String, '/arm/status', lambda m: (st.clear(), st.update(json.loads(m.data))), latched)
    pose, gate = n.create_publisher(String, '/arm/pose', 10), n.create_publisher(Float64, '/hopper/gate_cmd', 10)

    def spin(secs, until=None):
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.02)
            if until and until():
                return True
        return False

    try:
        wrong = Board('ESP32_DRIVE')
        p = driver(wrong, conf)
        b = Board()
        check('wrong board', p.wait(timeout=20) != 0 and not wrong.joints, 'the drive board on that port is refused')
        driver(b, conf)
        check('link', spin(12, lambda: st.get('board', {}).get('deg')), f'board answers: {st.get("board")}')
        spin(1.0)
        check('quiet start', not b.joints, 'nothing moves before the first command')

        cfg = servo_lib.load_config(conf, 'esp32_arm')
        sv, home = cfg['servo_objs'], cfg['esp32_arm']['home_deg']

        def go(name):
            pose.publish(String(data=name))
            want = [sv[j].to_board(cfg['poses'][name][j]) for j in servo_lib.ARM_JOINTS]
            ok = spin(20, lambda: max(abs(x - y) for x, y in zip(b.sim.cur[:4], want)) < 0.3)
            err = st.get('error', '')
            return ok and not err, [round(v) for v in want], err

        spin(0.5)
        ok, want, err = go('carry')
        first = max(abs(x - y) for x, y in zip(b.joints[0][:4], home[:4])) if b.joints else 999
        check('first move', ok and first < 5, f'ramps from the board\'s home ({first:.1f} deg away) to carry {want} {err}')
        for name in ('dig', 'curl', 'raise', 'carry', 'lift', 'pour'):
            ok, want, err = go(name)
            check(name, ok, f'board servos at {want} {err}')
        step = max(max(abs(x - y) for x, y in zip(p, q)) for p, q in zip(b.joints, b.joints[1:]))
        check('smooth', step < 5, f'largest step between commands {step:.1f} deg')
        for v, want in ((0.25, 110), (0.0, 20)):
            gate.publish(Float64(data=v))
            check('gate ' + ('open' if v else 'closed'), spin(4, lambda: abs(b.sim.cur[4] - want) < 0.5), f'{want} deg')

        b.mute = True
        check('silent board', spin(4, lambda: 'silent' in st.get('error', '') and not st['enabled']), 'the arm stops: ' + st.get('error', ''))
        pose.publish(String(data='lift'))
        check('then refused', spin(2, lambda: 'pose lift: REFUSED' in st.get('error', '')), 'the mission is told: ' + st.get('error', ''))
        b.mute = False
        spin(1.0)
        ok, _, err = go('lift')
        check('recovers', ok, f'moves again once the board answers {err}')
        b.restart()
        seen = spin(4, lambda: 'restarted' in st.get('error', '') and not st['enabled'])
        k = len(b.joints)
        spin(1.0)
        check('board restart', seen and len(b.joints) == k, 'no more commands after it: ' + st.get('error', ''))
    finally:
        for p in procs:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:
                    p.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    p.kill()
    print('\nARM BRIDGE OK' if not fails else f'\nARM BRIDGE FAILED: {", ".join(fails)}')
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
