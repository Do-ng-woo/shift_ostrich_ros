"""Hardware 2 lower body: offline preview, measured readout, or calibrated commands."""
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    share = Path(get_package_share_directory('shift_ostrich'))
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in ('preview', 'read', 'command'):
        raise ValueError('mode must be preview, read or command')
    config_path = Path(LaunchConfiguration('config_path').perform(context)).resolve()
    config = yaml.safe_load(config_path.read_text())
    urdf_path = share / 'assets/lower_body/urdf/lower_body.urdf'
    robot = ET.parse(urdf_path).getroot()
    names = {j.get('name') for j in robot.findall('joint')}
    joints = config['joints']
    if config.get('hardware_id') != 2 or {j['joint_name'] for j in joints} != names or sorted(j['id'] for j in joints) != list(range(1, 11)):
        raise ValueError('Expected hardware 2 config with the ten lower-body joints and IDs 1..10')
    if mode == 'command' and any(j.get('direction') not in (-1, 1) or not j.get('direction_checked') or j.get('center_tick') is None or not j.get('zero_checked') for j in joints):
        raise ValueError('Verify and save direction and center_tick for all ten joints before command mode')
    for mesh in robot.iter('mesh'):
        mesh.set('filename', (urdf_path.parent / mesh.get('filename')).resolve().as_uri())
    nodes = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                  parameters=[{'robot_description': ET.tostring(robot, encoding='unicode')}]),
             Node(package='tf2_ros', executable='static_transform_publisher',
                  arguments=['--frame-id', 'world', '--child-frame-id', 'base_link'])]
    if mode == 'preview':
        nodes.append(Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'))
    else:
        nodes.extend([
            Node(package='shift_ostrich', executable='dxl_joint_state_bridge.py', output='screen',
                 parameters=[{'config_path': str(config_path), 'torque_on_start': mode == 'command',
                              'center_on_start': False, 'torque_off_on_shutdown': mode == 'command',
                              'enable_joint_state_commands': mode == 'command',
                              'enable_trajectory_commands': False, 'enable_velocity_commands': False,
                              'enable_opencr_imu': False, 'publish_present_joint_states': True,
                              'present_joint_state_topic': '/hardware_2/joint_states',
                              'joint_command_topic': '/hardware_2/joint_commands'}]),
            Node(package='joint_state_publisher', executable='joint_state_publisher',
                 parameters=[{'source_list': ['/hardware_2/joint_states']}])])
        if mode == 'command':
            nodes.append(Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
                              remappings=[('/joint_states', '/hardware_2/joint_commands')]))
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2',
                          arguments=['-d', str(share / 'config/hardware_rviz.rviz')]))
    return nodes


def generate_launch_description():
    share = Path(get_package_share_directory('shift_ostrich'))
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='preview', description='preview | read | command'),
        DeclareLaunchArgument('config_path', default_value=str(share / 'config/hardware_2.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=setup),
    ])
