"""Localization on a saved map: map_server + AMCL, using config/localization.yaml.

The map is the active one on the data volume (<data_dir>/maps/active, chosen on the
phone page's Map tab; rainbow_brain.maps): localization.yaml's yaml_filename names
the default and the repo's maps/ seeds an empty volume.

The map is read-only here: losing localization only makes AMCL's pose
wrong, it cannot change the map (slam_toolbox's localization mode adds its
scans to the map and damaged it). For mapping a new place, stop this program
and start rainbow_slam instead (never both: both publish map -> odom).

At start, pose_keeper (rainbow_drivers) gives AMCL the last pose it saved
(power-on, a restart of this program), unless the robot was picked up since.
Without one, global localization spreads AMCL's guesses over the whole map.
They settle when the robot drives or turns a little; until then the pose is
meaningless, so do not send Nav2 goals right after such a start. In rooms that
look alike it can settle in the wrong one; a robot carried somewhere while it
was off starts at its old pose: then give a pose estimate (/initialpose).

AMCL publishes map -> odom only while it gets scans, and the lidar idles at
rest (lidar_power): map_tf_keeper (rainbow_drivers) holds AMCL's last
transform meanwhile, so the map frame (Nav2's bringup, goals sent at rest)
stays available.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare
from rainbow_brain import maps
import yaml

DATA_DIR = '/data/rainbow'
# Lifecycle heartbeats every 1 s, not Nav2's 0.1 s (see navigation.launch.py)
BOND = {'bond_heartbeat_period': 1.0}


def active_map():
    """(name, yaml path) of the map to localize on (rainbow_brain.maps)."""
    path = os.path.join(get_package_share_directory('rainbow_bringup'),
                        'config', 'localization.yaml')
    with open(path) as f:
        config = yaml.safe_load(f)
    default = config['map_server']['ros__parameters']['yaml_filename']
    return maps.active_map(DATA_DIR, os.path.dirname(default),
                           os.path.splitext(os.path.basename(default))[0])


def generate_launch_description():
    params_file = PathJoinSubstitution(
        [FindPackageShare('rainbow_bringup'), 'config', 'localization.yaml'])
    name, map_yaml = active_map()
    return LaunchDescription([
        # map_server, AMCL and their lifecycle manager composed in one process, as
        # Nav2 is (navigation.launch.py): as three processes they cost ~19% of a
        # core at rest, most of it per-process DDS and /tf overhead
        Node(package='rclcpp_components', executable='component_container_isolated',
             name='localization_container', output='screen'),
        LoadComposableNodes(
            target_container='localization_container',
            composable_node_descriptions=[
                ComposableNode(package='nav2_map_server', plugin='nav2_map_server::MapServer',
                               name='map_server',
                               parameters=[params_file, BOND, {'yaml_filename': map_yaml}]),
                ComposableNode(package='nav2_amcl', plugin='nav2_amcl::AmclNode',
                               name='amcl', parameters=[params_file, BOND]),
                ComposableNode(package='nav2_lifecycle_manager',
                               plugin='nav2_lifecycle_manager::LifecycleManager',
                               name='lifecycle_manager_localization',
                               parameters=[params_file]),
            ],
        ),
        # Holds AMCL's last map -> odom while the lidar idles (AMCL's tolerance). 4 Hz,
        # not 10: stamped 0.5 s ahead, the newest is always >= 0.25 s in the future, and
        # every /tf message is decoded by ~12 Nav2 TF listeners (2026-11-29)
        Node(package='rainbow_drivers', executable='map_tf_keeper', name='map_tf_keeper',
             parameters=[{'transform_tolerance_s': 0.5, 'rate_hz': 4.0}], output='screen'),
        # The last saved pose once AMCL is active and has the map, else global
        # localization
        Node(package='rainbow_drivers', executable='pose_keeper', name='pose_keeper',
             parameters=[{'map_name': name, 'data_dir': DATA_DIR}],
             output='screen'),
    ])
