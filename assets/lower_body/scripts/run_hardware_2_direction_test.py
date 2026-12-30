#!/usr/bin/env python3
"""Run the source-tree RViz/motor comparison tool without a build step."""
import os
from pathlib import Path
import subprocess
import sys


def main():
    # Load the standard ROS environment once, then use the system ROS Python.
    if os.environ.get('_SHIFT_HW2_ROS_READY') != '1':
        result = subprocess.run(
            ['bash', '-c', 'source /opt/ros/jazzy/setup.bash && env -0'],
            check=True, stdout=subprocess.PIPE)
        env = dict(item.split('=', 1) for item in result.stdout.decode().split('\0') if '=' in item)
        env['_SHIFT_HW2_ROS_READY'] = '1'
        os.execve('/usr/bin/python3', ['/usr/bin/python3', str(Path(__file__).resolve()), *sys.argv[1:]], env)
    from launch import LaunchService
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from launch import LaunchDescription
    root = Path(__file__).resolve().parents[3]
    service = LaunchService(argv=sys.argv[1:])
    service.include_launch_description(LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(root / 'launch/hardware_2_direction_test.launch.py')),
            launch_arguments={'config_path': str(root / 'config/hardware_2.yaml')}.items())
    ]))
    return service.run()


if __name__ == '__main__':
    raise SystemExit(main())
