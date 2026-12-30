"""RViz + raw motor direction sliders, without assuming calibrated encoder zeros."""
from pathlib import Path
import xml.etree.ElementTree as ET
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    source_root = Path(__file__).resolve().parents[1]
    share = source_root if (source_root / 'assets/lower_body/scripts/hardware_2_direction_test.py').is_file() else Path(get_package_share_directory('shift_ostrich'))
    config_path = Path(LaunchConfiguration('config_path').perform(context)).resolve()
    if not config_path.is_file():
        raise ValueError(f'Configuration not found: {config_path}')
    path = share / 'assets/lower_body/urdf/lower_body.urdf'
    robot = ET.parse(path).getroot()
    for mesh in robot.iter('mesh'):
        mesh.set('filename', (path.parent / mesh.get('filename')).resolve().as_uri())
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ET.tostring(robot, encoding='unicode')}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'world', '--child-frame-id', 'base_link']),
        ExecuteProcess(cmd=[sys.executable, str(share / 'assets/lower_body/scripts/hardware_2_direction_test.py'),
                            '--ros-args', '-p', f'config_path:={config_path}'], output='screen')
        if (share / 'assets/lower_body/scripts/hardware_2_direction_test.py').is_file() else
        Node(package='shift_ostrich', executable='hardware_2_direction_test.py', output='screen',
             parameters=[{'config_path': str(config_path)}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'config/hardware_rviz.rviz')]),
    ]


def generate_launch_description():
    source_root = Path(__file__).resolve().parents[1]
    share = source_root if (source_root / 'assets/lower_body/scripts/hardware_2_direction_test.py').is_file() else Path(get_package_share_directory('shift_ostrich'))
    return LaunchDescription([
        DeclareLaunchArgument('config_path', default_value=str(share / 'config/hardware_2.yaml')),
        OpaqueFunction(function=setup),
    ])
