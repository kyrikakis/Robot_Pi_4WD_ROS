"""The phone remote (rainbow_web): a web page on port 80, http://rainbow.local/.

With the mapper (rainbow_brain): mapping on demand, the saved maps and auto map, the
page's Map tab. Here, not with the brain: the mapper restarts the brain when the map
changes.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import yaml


def default_map():
    """(seed dir, default map name) from config/localization.yaml (rainbow_brain.maps)."""
    path = os.path.join(get_package_share_directory('rainbow_bringup'),
                        'config', 'localization.yaml')
    with open(path) as f:
        config = yaml.safe_load(f)
    default = config['map_server']['ros__parameters']['yaml_filename']
    return os.path.dirname(default), os.path.splitext(os.path.basename(default))[0]


def generate_launch_description():
    seed_dir, default = default_map()
    return LaunchDescription([
        # Teleop top speed 0.60 m/s (node default 0.45; 2026-12-08, the owner: a bit
        # faster). The motors held 0.3 m/s at ~25-50 of ~165 PID output on the floor
        Node(package='rainbow_web', executable='web', output='screen',
             parameters=[{'max_linear': 0.60}],
             # back within seconds if it ever dies (2026-12-09: it stayed down)
             respawn=True, respawn_delay=3.0),
        Node(package='rainbow_brain', executable='mapper', output='screen',
             parameters=[{'data_dir': '/data/rainbow', 'seed_dir': seed_dir,
                          'default_map': default}],
             respawn=True, respawn_delay=3.0),
    ])
