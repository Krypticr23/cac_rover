#!/usr/bin/env python3
"""
The small test bot (testbot/README.md): tag localizer, safety monitor, slam_toolbox, Nav2 and
the drive-only mission. Jazzy only.

    ros2 launch cac_rover testbot.launch.py                          # sensors, wheels, Nav2; no mission
    ros2 launch cac_rover testbot.launch.py mission:=true            # ... and one drive-only cycle
    ros2 launch cac_rover testbot.launch.py fake:=true mission:=true # no hardware at all

    # stop the wheels at any time (the bridge holds them until false):
    ros2 topic pub --once /estop std_msgs/msg/Bool '{data: true}'

fake:=true runs scripts/fake_testbot.py (motor board, sensor board, camera) and connects both
bridges to it on 127.0.0.1. motor_port, sensor_port and camera_device are then IGNORED, the camera
node is not started, and ROS discovery stays on this computer so that no real rover on the network
receives the fake's /cmd_vel.

If the bridge, sensor_bridge, EKF, slam_toolbox, robot_state_publisher or safety_monitor exits,
the whole launch shuts down, which stops the wheels. A node that hangs, or a sensor that goes
silent, is the bridge's job (guard:=true, see testbot_bridge.py).
"""

import math
import os
import sys

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, Shutdown, TimerAction)
from launch.events import matches_action
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

SHARE = get_package_share_directory('cac_rover')
TESTBOT = os.path.join(SHARE, 'testbot')
SCRIPTS = os.path.join(TESTBOT, 'scripts')
CONFIG = os.path.join(TESTBOT, 'config')

sys.path.insert(0, SCRIPTS)
from testbot_arena import MISSION_ARGS, camera_mount  # noqa: E402

FAKE_MOTOR_PORT, FAKE_SENSOR_PORT = 18888, 18889
NAV2_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']


def vital(name):
    """on_exit of the nodes without which the bot must not drive."""
    def down(context):
        if context.is_shutdown:          # Ctrl-C: they all exit now
            return []
        return [LogInfo(msg=f'{name} exited: shutting everything down, wheels stop'),
                Shutdown(reason=f'{name} exited')]
    return OpaqueFunction(function=down)


def script(name, args=(), on_exit=None, **params):
    """One of testbot/scripts, with ROS parameters."""
    cmd = ['python3', os.path.join(SCRIPTS, name + '.py'), *args]
    if params:
        cmd.append('--ros-args')
        for k, v in params.items():
            cmd += ['-p', f'{k}:={v}']
    return ExecuteProcess(cmd=cmd, name=name, output='screen', on_exit=on_exit)


def shared(name, args=(), on_exit=None, **params):
    """One of the repo's scripts/, unmodified, with the small course's numbers (run_shared.py)."""
    action = script('run_shared', [name + '.py', *args], **params)
    return ExecuteProcess(cmd=action.cmd, name=name, output='screen', on_exit=on_exit)


def slam_toolbox():
    # a lifecycle node: without configure + activate it never publishes a map (rover_real.launch.py)
    node = LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                         namespace='', output='screen', on_exit=vital('slam_toolbox'),
                         parameters=[os.path.join(CONFIG, 'slam_toolbox_testbot.yaml'),
                                     {'use_lifecycle_manager': False}])

    def change(t):
        return EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(node), transition_id=t))

    return [node, change(Transition.TRANSITION_CONFIGURE),
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=node, start_state='configuring', goal_state='inactive',
                entities=[change(Transition.TRANSITION_ACTIVATE)]))]


def nav2():
    params = os.path.join(CONFIG, 'nav2_testbot.yaml')
    trees = os.path.join(SHARE, 'config', 'behavior_trees')

    def node(package, name, *more):
        return Node(package=package, executable=name, name=name, output='screen', parameters=[params, *more])

    return [
        node('nav2_controller', 'controller_server'),
        node('nav2_planner', 'planner_server'),
        node('nav2_behaviors', 'behavior_server'),
        node('nav2_bt_navigator', 'bt_navigator', {
            'default_nav_to_pose_bt_xml': os.path.join(trees, 'navigate_no_spin.xml'),
            'default_nav_through_poses_bt_xml': os.path.join(trees, 'navigate_through_poses_no_spin.xml')}),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': False, 'autostart': True, 'node_names': NAV2_NODES}]),
    ]


def switch(name, value):
    v = value.strip().lower()
    if v not in ('true', 'false'):         # a typo in fake:= must not start the real motors
        raise RuntimeError(f'{name}:= must be true or false, not {value!r}')
    return v == 'true'


def launch_setup(context):
    a = context.launch_configurations
    on = {k: switch(k, a[k]) for k in ('fake', 'mission', 'rviz', 'guard')}

    if on['fake']:
        os.environ['TESTBOT_CAMERA_MOUNT'] = ''      # the fake camera is level and its tags upright
        motor_port, sensor_port = f'tcp://127.0.0.1:{FAKE_MOTOR_PORT}', f'tcp://127.0.0.1:{FAKE_SENSOR_PORT}'
        out = [SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
               SetEnvironmentVariable('ROS_STATIC_PEERS', ''),
               SetEnvironmentVariable('TESTBOT_CAMERA_MOUNT', ''),
               LogInfo(msg='fake:=true: no hardware; motor_port, sensor_port and camera_device are ignored'),
               script('fake_testbot', ['--motor-port', str(FAKE_MOTOR_PORT),
                                       '--sensor-port', str(FAKE_SENSOR_PORT)])]
    else:
        motor_port, sensor_port = a['motor_port'], a['sensor_port']
        camera = {'calibration_file': os.path.join(CONFIG, 'camera_calibration.yaml')}
        if a['camera_device']:                 # an empty value is not a valid parameter override
            camera['device'] = a['camera_device']
        out = [script('webcam_node', **camera)]

    mount = camera_mount()
    urdf = xacro.process_file(os.path.join(TESTBOT, 'urdf', 'testbot.urdf.xacro'), mappings={
        'cam_roll': str(math.radians(mount['roll_deg'])), 'cam_pitch': str(math.radians(mount['pitch_deg'])),
        'cam_height': str(mount['height'])}).toxml()
    out += [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             on_exit=vital('robot_state_publisher'),
             parameters=[{'robot_description': urdf}]),
        script('testbot_bridge', on_exit=vital('testbot_bridge'), port=motor_port,
               guard=str(on['guard']).lower(), camera_required=str(on['mission']).lower(),
               front_stop=float(a['front_stop'])),
        # README "Calibration"; self_sectors: bearing deg, half width deg, max m of each part of the bot
        script('sensor_bridge', on_exit=vital('sensor_bridge'), port=sensor_port,
               lidar_mirror='true', lidar_yaw_deg=8.0,
               min_range=0.15, max_range=4.0, gyro_scale=0.017453,
               self_sectors='[-8.0, 4.0, 0.25, 173.0, 4.0, 0.20]'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='screen',
             on_exit=vital('ekf_node'),
             parameters=[os.path.join(CONFIG, 'ekf_testbot.yaml')]),
        *slam_toolbox(),
        *nav2(),
        shared('marker_localizer', image_topic='/camera/image_raw', camera_info_topic='/camera/camera_info',
               imu_topic='/imu/data', tag_family='apriltag',
               height_tol=0.25, tilt_tol=0.35),   # loose: a hand-mounted camera (shared default 0.12 m, 0.14 rad)
        shared('arena_keepout'),
        shared('safety_monitor', on_exit=vital('safety_monitor'), motion_source='scan', base_frame='base_footprint', imu_topic='/imu/data'),
        shared('trail_publisher'),
    ]
    if on['mission']:
        args = list(MISSION_ARGS)
        args[args.index('--pile') + 1] = a['pile']
        out.append(TimerAction(period=float(a['mission_delay']), actions=[shared('autonomous_mission', args)]))
    if on['rviz']:
        out.append(Node(package='rviz2', executable='rviz2', output='screen',
                        arguments=['-d', os.path.join(CONFIG, 'testbot.rviz')]))
    return out


def generate_launch_description():
    arg = DeclareLaunchArgument
    return LaunchDescription([
        arg('fake', default_value='false', description='true: no hardware, everything on 127.0.0.1'),
        arg('mission', default_value='false', description='true: autonomous_mission.py --real --drive-only, one cycle'),
        arg('motor_port', default_value='tcp://192.168.1.28:8888',
            description='motor board, tcp://host:port (the router may change it) or a serial device'),
        arg('sensor_port', default_value='auto', description='LiDAR + IMU board; auto = the first CH340'),
        arg('camera_device', default_value='',
            description='/dev/v4l/by-id/... or a number; empty = the camera named "USB Video"'),
        arg('rviz', default_value='false'),
        arg('guard', default_value='true',
            description='false: the wheels turn even with dead sensors or localization (raised wheels only)'),
        arg('front_stop', default_value='0.12',
            description='m ahead of the nose where a LiDAR return blocks forward motion; 0 = off'),
        arg('mission_delay', default_value='20.0', description='s before the mission starts; Nav2 up first'),
        arg('pile', default_value=MISSION_ARGS[MISSION_ARGS.index('--pile') + 1],
            description='X,Y arena m: pile face x, lane y'),
        OpaqueFunction(function=launch_setup),
    ])
