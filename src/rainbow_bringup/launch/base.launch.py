"""Rainbow's base: everything needed for the robot to move and know where it is.

The micro-ROS agent (the bridge to the ESP board) is in microros.launch.py,
run as its own supervisor program so restarting the base does not disconnect
the ESP.

  - robot description and TF tree
  - BNO055 IMU
  - EKF: fuses wheel odometry and the BNO055 into /odom
  - velocity watchdog, eyes, IP publisher

The ToF depth camera is in tof.launch.py (supervisor program rainbow_tof), so
changing it does not restart the EKF, which would jump the odometry under SLAM.
The head is in head.launch.py (rainbow_head) for the same reason.
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.substitutions import FindPackageShare


def config(name):
    return PathJoinSubstitution([FindPackageShare('rainbow_bringup'), 'config', name])


def generate_launch_description():
    return LaunchDescription([
        # The head node (head.launch.py) publishes the head joints, so no
        # joint_state_publisher
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('rainbow_description'), 'launch', 'description.launch.py'])),
            launch_arguments={'joint_state_publisher': 'false'}.items(),
        ),

        # The stock bno055 driver's setup with a leaner read: only /bno055/imu at
        # 50 Hz and temp at 1 Hz (rainbow_drivers/bno055_lean.py)
        Node(
            package='rainbow_drivers',
            executable='bno055_lean',
            parameters=[config('bno055.yaml')],
            respawn=True,
            respawn_delay=2.0,
        ),

        # A lifecycle node since Lyrical (robot_localization 3.11): autostart
        # configures and activates it, as Jazzy's plain node started itself
        LifecycleNode(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            namespace='',
            autostart=True,
            parameters=[config('ekf.yaml')],
            remappings=[('odometry/filtered', 'odom')],
        ),

        # 20 Hz so commands reach the ESP as often as Nav2's controller sends them.
        # Mecanum wheels driven skid-steer (2026-12-07): angular_gain 1.0 (the ESP's
        # half_track_mm 165 turns at 1.00-1.08 of the command on the rugs) and
        # min_inner_ratio 0 (arcs down to an inner wheel near 0 measured fine: no
        # scrub, low motor load). The rubber wheels' values were angular_gain 1.1 and
        # min_inner_ratio 0.15 (tight arcs pivoted and scrubbed).
        Node(package='rainbow_drivers', executable='cmd_vel_watchdog',
             parameters=[{'rate': 20.0, 'angular_gain': 1.0, 'min_inner_ratio': 0.0}]),
        Node(package='rainbow_drivers', executable='eyes', respawn=True, respawn_delay=2.0),
        Node(package='rainbow_drivers', executable='ip_publisher'),
    ])
