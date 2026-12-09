"""Arducam ToF depth camera (rainbow_drivers tof node).

Its own supervisor program (rainbow_tof): restarting it does not touch the EKF
or SLAM, unlike restarting the base.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rainbow_drivers',
            executable='tof',
            # The sensor always runs at ~25-30 fps and the SDK's depth computation
            # costs the same either way; frame_rate sets how many clouds Nav2's
            # voxel layers have to process. 15 fps: obstacles within ~70 ms.
            # FOV measured with scripts/calibrate_tof.py (camera height + lidar
            # corridor width); the spec sheet's 64.3 x 50.4 is too wide
            # Far obstacle height lowered from 3.5 cm to pick up shorter bumps.
            # Near 1.2 cm up to 0.8 m: a desk foot on the hard floor next to the
            # carpet reads only ~1.4-2.4 cm above the carpet the robot stands on
            # (measured 2026-11-25), and was missed at 2 cm / 0.7 m. 1.5 cm made
            # floor ghosts on 2026-11-20, before the per-frame floor plane; with
            # it the carpet reads within +-0.5 cm.
            # Near zone 1.0 m (2026-12-08): the desk leg's foot reaches 23 cm in
            # front of its upright, its tip at 0.87 m reading 1.3-2.8 cm (the
            # foot's top and the shiny chair mat give no return), missed at 2.5 cm.
            # Carpet at 0.8-1.0 m: p99.9 +1.1-1.2 cm, as at 0.4-0.6 m; no floor
            # pixels marked in 30 frames
            # Obstacles 5 cm nearer (2026-12-09): against the lidar on the same objects
            # the ToF read +5 cm at 0.7 m (bed corner), +5 cm at 1.04 m (desk upright),
            # +3-9 cm at 1.3 m, angles alike; the robot hit the desk foot it had marked.
            # Obstacle points only: the floor test keeps the measured ranges
            parameters=[{'frame_rate': 15,
                         'obstacle_range_offset': -0.05,
                         'horizontal_fov_deg': 48.5,
                         'vertical_fov_deg': 39.3,
                         'near_distance': 1.0,
                         'obstacle_min_height_near': 0.012,
                         'obstacle_min_height_far': 0.025}],
            respawn=True,
            respawn_delay=5.0,
        ),
    ])
