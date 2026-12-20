"""Standard racer launch entrypoint.

Teams copy this package to acorn_racer_<team_name>, update the package name
below, and keep this file at launch/racer.launch.py.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="acorn_racer_template",
            executable="freespace_racer.py",
            name="freespace_racer",
            output="screen",
        ),
    ])
