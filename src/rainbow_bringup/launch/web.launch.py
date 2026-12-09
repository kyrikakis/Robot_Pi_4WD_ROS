"""The phone remote (rainbow_web): a web page on port 80, http://rainbow.local/."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # Teleop top speed 0.60 m/s (node default 0.45; 2026-12-08, the owner: a bit
        # faster). The motors held 0.3 m/s at ~25-50 of ~165 PID output on the floor
        Node(package='rainbow_web', executable='web', output='screen',
             parameters=[{'max_linear': 0.60}],
             # back within seconds if it ever dies (2026-12-09: it stayed down)
             respawn=True, respawn_delay=3.0),
    ])
