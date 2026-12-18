"""Start a headless Fortress world and the ROS interfaces; GUI is optional."""
import os
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    description = Path(get_package_share_directory('robowheels_description'))
    simulation = Path(get_package_share_directory('robowheels_sim'))
    robot = (description / 'urdf/robot.urdf').read_text()
    # Absolute mesh paths also work in Gazebo after URDF -> SDF conversion.
    gazebo_robot = robot.replace('package://robowheels_description/', str(description) + '/')
    gamepad = IfCondition(LaunchConfiguration('gamepad'))
    model = ET.fromstring(robot)
    arm_bridges = []
    arm_parameters = {}
    for plugin in model.findall('./gazebo/plugin'):
        topic = plugin.findtext('topic', '')
        if not topic.startswith('/sim/arms/'):
            continue
        name = topic.rsplit('/', 1)[1]
        joint = model.find(f"./joint[@name='{plugin.findtext('joint_name')}']")
        limit = joint.find('limit')
        arm_parameters[f'arm.{name}'] = [
            float(limit.get('lower')),
            float(plugin.findtext('initial_position', '0')),
            float(limit.get('upper')),
        ]
        arm_bridges.append(f'{topic}@std_msgs/msg/Float64]ignition.msgs.Double')
    arm_nodes = [Node(package='ros_gz_bridge', executable='parameter_bridge', name='arm_bridge',
                      arguments=arm_bridges, condition=gamepad, output='screen')] if arm_bridges else []
    return LaunchDescription([
        DeclareLaunchArgument('gamepad', default_value='false'),
        DeclareLaunchArgument('world', default_value=str(simulation / 'worlds/empty.sdf')),
        DeclareLaunchArgument('joy_dev', default_value='/dev/input/js0'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('web', default_value='true'),
        DeclareLaunchArgument('foxglove', default_value='true'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', str(description.parent) + os.pathsep + os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')),
        ExecuteProcess(cmd=['ign', 'gazebo', '-r', '-s', LaunchConfiguration('world')], output='screen'),
        ExecuteProcess(cmd=['ign', 'gazebo', '-g'], condition=IfCondition(LaunchConfiguration('gui')), output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot, 'use_sim_time': True}], output='screen'),
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world', 'robowheels', '-name', 'robowheels', '-string', gazebo_robot, '-z', '0.01'], output='screen'),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': str(simulation / 'config/bridge.yaml'), 'use_sim_time': True}], output='screen'),
        Node(package='robowheels_sim', executable='cmd_vel_watchdog.py',
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='joy_linux', executable='joy_linux_node', name='sim_joy', condition=gamepad,
             parameters=[{'dev': LaunchConfiguration('joy_dev'), 'deadzone': 0.10,
                          'autorepeat_rate': 20.0}], output='screen'),
        Node(package='robowheels_sim', executable='sim_gamepad.py', condition=gamepad,
             parameters=[arm_parameters], output='screen'),
        *arm_nodes,
        Node(package='robowheels_sim', executable='web_viewer.py',
             condition=IfCondition(LaunchConfiguration('web')),
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='rviz2', executable='rviz2',
             condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(simulation / 'config/control.rviz')],
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='foxglove_bridge', executable='foxglove_bridge',
             parameters=[{'port': 8765, 'address': '0.0.0.0', 'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('foxglove')), output='screen'),
    ])
