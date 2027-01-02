"""Arm servos + robot model:

    ros2 launch bot_arm arm.launch.py backend:=none|serial|pca9685|esp32_arm port:=/dev/ttyUSB0 gui:=true rviz:=true start_pose:=zero

rsp:=false leaves the robot model to someone else: the whole robot's launch
(cac_rover rover_autonomy.launch.py arm:=servo) publishes cac_bot with this arm,
and the driver's /joint_states moves its arm joints.

backend: empty = the one in config/servos.yaml (none = no hardware, RViz only).
start_pose: empty = servos stay limp until the first command.

sim:=true is for the Gazebo sim (cac_sim sim.launch.py model:=cac_bot arm:=servo,
or cac_sim servo_arm_sim.launch.py, which includes this): backend gazebo, sim
time, and NO robot_state_publisher / RViz of its own, because cac_sim already
publishes the robot model and TF.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC, PythonExpression
from launch_ros.actions import Node


def driver(context):
    sim = LC('sim').perform(context).lower() in ('true', '1')
    p = {'start_pose': LC('start_pose').perform(context), 'use_sim_time': sim}
    backend = LC('backend').perform(context) or ('gazebo' if sim else '')
    if backend:
        p['backend'] = backend
    if backend == 'esp32_arm':
        os.environ['BOT_ARM_PROFILE'] = backend      # the slider panel reads the same limits
    port = LC('port').perform(context)
    if port:
        p['port'] = port
    nodes = [Node(package='bot_arm', executable='servo_driver.py', output='screen', parameters=[p])]
    if LC('gui').perform(context).lower() in ('true', '1'):
        nodes.append(Node(package='bot_arm', executable='arm_gui.py',
                          parameters=[{'use_sim_time': sim}]))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('bot_arm')
    with open(os.path.join(share, 'urdf', 'bot.urdf')) as f:
        urdf = f.read()
    not_sim = PythonExpression(["'", LC('sim'), "'.lower() not in ('true', '1')"])
    own_rsp = PythonExpression([not_sim, " and '", LC('rsp'), "'.lower() in ('true', '1')"])
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value=''),
        DeclareLaunchArgument('start_pose', default_value=''),
        DeclareLaunchArgument('port', default_value='', description='serial device for backend serial'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('rsp', default_value='true',
                              description='false: no robot_state_publisher here (the robot launch has one)'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf}], condition=IfCondition(own_rsp)),
        OpaqueFunction(function=driver),
        Node(package='rviz2', executable='rviz2',
             condition=IfCondition(PythonExpression([not_sim, " and '", LC('rviz'), "'.lower() in ('true', '1')"])),
             arguments=['-d', os.path.join(share, 'config', 'bot.rviz')]),
    ])
