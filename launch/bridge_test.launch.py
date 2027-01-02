#!/usr/bin/env python3
"""
BENCH TEST, NO ROVER: rover_bridge.py against a simulated motor board, with the same
protocol, encoder settings and wiring arguments rover_real.launch.py gives the real one.

    ros2 launch cac_rover bridge_test.launch.py
    python3 scripts/bridge_check.py              # or: the whole test by itself, PASS / FAIL

    # second terminal, to drive (keyboard; i/j/l/, and k to stop):
    ros2 run teleop_twist_keyboard teleop_twist_keyboard

    # watch it
    ros2 topic echo /rover/status

    # the actual board on the desk instead of the simulated one. THE MOTORS WILL
    # TURN if they are wired up: wheels off the ground, or the drivers unpowered.
    ros2 launch cac_rover bridge_test.launch.py mcu_port:=/dev/rover_mcu

Starts
  scripts/fake_rover_base.py  the simulated board (not when mcu_port is set). By default the
                              v2 ESP32 sketch (motor_esp32_v2): DRIVE in, ENC at 50 Hz out,
                              with the rover's dead FL encoder (fake_enc_weak)
  rover_bridge.py             /cmd_vel -> serial, ticks -> /odom + TF odom -> base_footprint

mcu_protocol:=cac is the older firmware/rover_base. `model` sets the wheel radius and
track, as in rover_real.launch.py. The defaults below must stay those of
rover_real.launch.py (tests/test_bridge_test_launch.py compares them). The simulated wheels
never slip, so /odom here is exact; that says the link and the arithmetic work, nothing
about odometry on the real ground.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node

FAKE_PORT = '/tmp/fake_rover_base'

# Wheel radius and track, m, per urdf/<model>.urdf.xacro (rover_real.launch.py DRIVE)
DRIVE = {
    'rover': (0.16, 0.74),
    'cac_bot': (0.0845, 0.4264),
}


def launch_setup(context):
    a = context.launch_configurations      # all plain strings by now
    model = a['model']
    if model not in DRIVE:
        raise RuntimeError(f'model:={model}: expected one of {sorted(DRIVE)}')
    wheel_r, track = DRIVE[model]
    protocol = a['mcu_protocol']

    def on(name):
        return a[name].lower() in ('true', '1')
    out = []
    if not a['mcu_port']:
        script = os.path.join(get_package_share_directory('cac_rover'), 'scripts', 'fake_rover_base.py')
        cmd = ['python3', script, '--link', FAKE_PORT, '--protocol', protocol,
               '--wheel-radius', str(wheel_r), '--ticks-per-rev', a['ticks_per_rev']]
        if protocol == 'drive':      # pwm 255 = the speed the bridge believes it is
            cmd += ['--max-speed', a['max_wheel_speed'], '--enc', '--enc-weak', a['fake_enc_weak'],
                    '--enc-stop', a['fake_enc_stop']]
        out.append(ExecuteProcess(cmd=cmd, name='fake_rover_base', output='screen'))
    out.append(Node(package='cac_rover', executable='rover_bridge.py', name='rover_bridge', output='screen',
                    parameters=[{'port': a['mcu_port'] or FAKE_PORT,
                                 'protocol': protocol,
                                 'encoders': on('encoders'),
                                 'enc_auto_drop': on('enc_auto_drop'),
                                 'ticks_per_rev': float(a['ticks_per_rev']),
                                 'ignore_encoders': a['ignore_encoders'],
                                 'pwm_limit': int(a['pwm_limit']),
                                 'max_wheel_speed': float(a['max_wheel_speed']),
                                 'track_scale': float(a['track_scale']),
                                 'swap_sides': on('swap_sides'),
                                 'invert_left': on('invert_left'),
                                 'invert_right': on('invert_right'),
                                 'wheel_radius': wheel_r,
                                 'track': track}]))
    return out


def generate_launch_description():
    arg = DeclareLaunchArgument
    return LaunchDescription([
        arg('model', default_value='cac_bot', description="wheel geometry: 'rover' or 'cac_bot'"),
        arg('mcu_port', default_value='', description='empty = the simulated board; else the real one'),
        arg('mcu_protocol', default_value='drive', description='drive (the ESP32 sketch) or cac (firmware/rover_base)'),
        # the rover's own settings: same names and defaults as rover_real.launch.py
        arg('swap_sides', default_value='false', description="the board's left output drives the right wheels"),
        arg('invert_left', default_value='false', description='left wheels run backwards when told forwards'),
        arg('invert_right', default_value='false', description='right wheels run backwards when told forwards'),
        arg('pwm_limit', default_value='80', description='mcu_protocol:=drive: max |pwm| sent, of 255'),
        arg('max_wheel_speed', default_value='0.445', description='wheel speed at pwm 255, m/s'),
        arg('track_scale', default_value='1.9', description='effective skid-steer track / track'),
        arg('encoders', default_value='true', description='false = dead-reckon from the commands'),
        arg('ignore_encoders', default_value='FL', description='broken encoders, e.g. FL or FL,RR'),
        arg('enc_auto_drop', default_value='true', description='drop an encoder that disagrees with its partner'),
        arg('ticks_per_rev', default_value='2800', description='encoder counts per wheel turn'),
        # the simulated board's faults
        arg('fake_enc_weak', default_value='fl=0', description='simulated bad encoders: WHEEL=FACTOR,...'),
        arg('fake_enc_stop', default_value='0', description='simulated board: ENC goes quiet after this many s (0 = never)'),
        OpaqueFunction(function=launch_setup),
    ])
