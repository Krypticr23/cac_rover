#!/usr/bin/env python3
"""
Slider panel for the arm servos (needs servo_driver.py running; started by
`ros2 launch bot_arm arm.launch.py gui:=true`). One slider per joint in degrees
(within the configured limits), a button per pose, Zero and Relax. The pulse
width each servo gets and its holding torque are shown next to its slider; a
refused move (collision) shows in red at the bottom.
"""
import json
import math
import tkinter as tk

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

import servo_lib


class Gui(Node):
    def __init__(self, root):
        super().__init__('arm_gui')
        self.cfg = servo_lib.load_config()
        self.cmd = self.create_publisher(JointState, '/arm/command', 10)
        self.pose = self.create_publisher(String, '/arm/pose', 10)
        self.relax = self.create_publisher(Bool, '/arm/relax', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/arm/status', self.on_status, qos)
        self.root = root
        self.dragging = set()
        self.vars, self.us_labels = {}, {}
        root.title('bot_arm servos')
        for r, (n, s) in enumerate(self.cfg['servo_objs'].items()):
            tk.Label(root, text=n, width=13, anchor='w').grid(row=r, column=0)
            v = tk.DoubleVar(value=0.0)
            sc = tk.Scale(root, from_=s.min_deg, to=s.max_deg, resolution=0.5, orient='horizontal',
                          length=420, variable=v, command=lambda _v, n=n: self.on_slide(n))
            sc.grid(row=r, column=1)
            sc.bind('<ButtonPress-1>', lambda _e, n=n: self.dragging.add(n))
            sc.bind('<ButtonRelease-1>', lambda _e, n=n: self.dragging.discard(n))
            self.vars[n] = v
            lab = tk.Label(root, text='-- us', width=18)
            lab.grid(row=r, column=2)
            self.us_labels[n] = lab
        bar = tk.Frame(root)
        bar.grid(row=len(self.vars), column=0, columnspan=3, pady=6)
        for p in self.cfg.get('poses', {}):
            tk.Button(bar, text=p, command=lambda p=p: self.pose.publish(String(data=p))).pack(side='left')
        tk.Button(bar, text='Relax', fg='red',
                  command=lambda: self.relax.publish(Bool(data=True))).pack(side='left', padx=12)
        self.state = tk.Label(root, text='waiting for servo_driver ...', anchor='w')
        self.state.grid(row=len(self.vars) + 1, column=0, columnspan=3, sticky='w')
        root.after(20, self.spin)

    def on_slide(self, name):
        if name not in self.dragging:
            return   # moved by a status update, not by the user
        m = JointState()
        m.name = [name]
        m.position = [math.radians(self.vars[name].get())]
        self.cmd.publish(m)

    def on_status(self, msg):
        st = json.loads(msg.data)
        for n, v in self.vars.items():
            if n not in self.dragging and n in st['target']:
                v.set(st['target'][n])
            us = st['us'].get(n)
            tq = st.get('torque_kgcm', {}).get(n)
            self.us_labels[n].config(text=(f'{us} us' if us else 'limp') +
                                     (f'  {tq:.0f} kg*cm' if tq is not None else ''))
        self.state.config(text=('ENABLED' if st['enabled'] else 'relaxed / not started') +
                          '   now: ' + ', '.join(f'{k[4:]} {v:+.1f}' for k, v in st['deg'].items()),
                          fg='black')
        if st.get('error'):
            self.state.config(text=st['error'], fg='red')

    def spin(self):
        # rclpy turns SIGINT/SIGTERM into a context shutdown, not an exit, and
        # Tk's loop would keep the window up forever: close it here.
        if not rclpy.ok():
            self.root.destroy()
            return
        try:
            rclpy.spin_once(self, timeout_sec=0)
        except Exception:  # noqa: BLE001  (context shut down mid-spin)
            self.root.destroy()
            return
        self.root.after(20, self.spin)


def main():
    rclpy.init()
    root = tk.Tk()
    gui = Gui(root)
    try:
        root.mainloop()
    finally:
        gui.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
