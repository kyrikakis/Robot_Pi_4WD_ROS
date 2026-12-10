"""Rainbow's local brain (rainbow_brain, see docs/brain.md) and the head tracker.

The map is the active one on the data volume (rainbow_brain.maps, as
localization.launch.py), so the places always belong to the map AMCL is using;
relocalization reads that map. Places are stored on the rainbow_data volume
(/data/rainbow, docker-compose.yaml). The mapper restarts this program when the
active map changes.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from rainbow_brain import maps
import yaml

DATA_DIR = '/data/rainbow'


def active_map():
    path = os.path.join(get_package_share_directory('rainbow_bringup'),
                        'config', 'localization.yaml')
    with open(path) as f:
        config = yaml.safe_load(f)
    default = config['map_server']['ros__parameters']['yaml_filename']
    return maps.active_map(DATA_DIR, os.path.dirname(default),
                           os.path.splitext(os.path.basename(default))[0])


def generate_launch_description():
    name, map_yaml = active_map()
    return LaunchDescription([
        Node(
            package='rainbow_brain',
            executable='brain',
            parameters=[{'map_name': name, 'map_yaml': map_yaml, 'data_dir': DATA_DIR}],
            output='screen',
            # back within seconds if it dies: the launch (the supervisor program) stays
            # up with the tracker alone, so supervisor never restarted it (2026-12-10)
            respawn=True, respawn_delay=3.0,
        ),
        # Head tracking (the brain's track skill starts and stops it)
        Node(package='rainbow_brain', executable='tracker', output='screen'),
    ])
