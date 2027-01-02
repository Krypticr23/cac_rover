#!/usr/bin/env python3
"""
Does the arm link work? No arm needed, about 50 s, PASS / FAIL per check.

    python3 scripts/arm_bridge_check.py

Runs arm_motions.py (the team's link code and recorded motions) against the team's SIMULATED arm
board over a pseudo serial port: the order the mission plays them in, the gate, a board restart
and an unplugged board. Own ROS domain, no real port opened. It cannot tell how the real arm
moves.
"""
import json
import os
import signal
import subprocess
import sys
import threading
import time
import tty

HERE = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(REPO, 'caterpillar_arm', 'Arm_GUI'))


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
    import arm_motion
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Float64, String
    fails, procs = [], []

    def check(name, ok, text):
        print(f'{"PASS" if ok else "FAIL"}  {name:22} {text}', flush=True)
        if not ok:
            fails.append(name)

    def driver(board):
        p = subprocess.Popen([sys.executable, os.path.join(HERE, 'arm_motions.py'), '--ros-args',
                              '-p', f'port:={board.port}', '-p', 'gate_open:=110.0', '-p', 'gate_closed:=20.0'],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        procs.append(p)
        return p

    rclpy.init()
    n = rclpy.create_node('arm_bridge_check')
    st, num = {}, [0]
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(String, '/arm/status', lambda m: (st.clear(), st.update(json.loads(m.data))), latched)
    motion, gate = n.create_publisher(String, '/arm/motion', 10), n.create_publisher(Float64, '/hopper/gate_cmd', 10)

    def spin(secs, until=None):
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.02)
            if until and until():
                return True
        return False

    def start(name):
        num[0] += 1
        motion.publish(String(data=f'{num[0]} {name}'))

    def finished():
        return st.get('n') == num[0] and st.get('state') in ('done', 'failed')

    try:
        wrong = Board('ESP32_DRIVE')
        p = driver(wrong)
        spin(7)
        check('wrong board', not st.get('connected') and not wrong.joints, 'the drive board on that port is never commanded')
        p.send_signal(signal.SIGINT)
        p.wait(timeout=6)
        st.clear()
        b = Board()
        driver(b)
        check('link', spin(12, lambda: st.get('connected')), f'board answers: {st.get("board")}')
        spin(1.0)
        check('quiet start', not b.joints, 'nothing moves before the first motion')
        folder = os.path.join(REPO, 'caterpillar_arm', 'Arm_GUI', 'motions')
        for name in ('Home Position', 'Intermediate position', 'Scoop 1', 'Dumping', 'Intermediate position'):
            t = time.time()
            start(name)
            ok = spin(40, finished) and st['state'] == 'done'
            want = arm_motion.load_csv(os.path.join(folder, name + '.csv'))[-1].angles
            off = max(abs(x - y) for x, y in zip(b.sim.cur[:4], want))
            check(name, ok and off < 1.1, f'{time.time() - t:.0f} s, ends {off:.1f} deg from the recording {st.get("error")}')
        for v, want in ((0.25, 110), (0.0, 20)):
            gate.publish(Float64(data=v))
            check('gate ' + ('open' if v else 'closed'), spin(4, lambda: abs(b.sim.cur[4] - want) < 0.5), f'{want} deg')
        start('Home Position')
        check('gate kept', spin(20, finished) and abs(b.sim.cur[4] - 20) < 0.5, 'an arm motion leaves the gate where it is')
        start('Intermediate position')
        spin(0.8)
        b.restart()
        check('board restart', spin(10, finished) and st['state'] == 'failed', 'the mission is told: ' + st.get('error', ''))
        b.mute = True
        check('board unplugged', spin(8, lambda: not st['connected'] and st['error']), 'the mission is told: ' + st.get('error', ''))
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
