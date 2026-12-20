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
