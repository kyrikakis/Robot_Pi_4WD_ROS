"""SLAM with slam_toolbox (online async, mapping), using config/slam_toolbox.yaml.

Started and stopped by the mapper (rainbow_brain, the phone page's Map tab), which
stops rainbow_localization first: both publish map -> odom, never run both. By hand:
supervisorctl stop rainbow_localization; supervisorctl start rainbow_slam.

To go on mapping a saved map, the mapper writes <data_dir>/maps/slam_session.yaml
(map_file_name: its pose graph, map_start_pose: where the robot is on it); its values
override the config's. Without it, a new map.

The same lifecycle start as slam_toolbox's online_async_launch.py (configure, then
activate), with use_sim_time false (that launch file's default is true).
"""

import os

from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition

SESSION = '/data/rainbow/maps/slam_session.yaml'


def generate_launch_description():
    params = [PathJoinSubstitution(
        [FindPackageShare('rainbow_bringup'), 'config', 'slam_toolbox.yaml'])]
    if os.path.isfile(SESSION):
        params.append(SESSION)
    params.append({'use_lifecycle_manager': False, 'use_sim_time': False})
    slam = LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node',
                         name='slam_toolbox', namespace='', output='screen',
                         parameters=params)
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[EmitEvent(event=ChangeState(
            lifecycle_node_matcher=matches_action(slam),
            transition_id=Transition.TRANSITION_ACTIVATE))]))
    return LaunchDescription([slam, configure, activate])
