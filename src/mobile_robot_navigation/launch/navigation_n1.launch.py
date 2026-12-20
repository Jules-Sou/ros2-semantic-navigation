# Navigation géométrique N1 : LiDAR, carte et Nav2.

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    navigation_share = get_package_share_directory(
        'mobile_robot_navigation'
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                navigation_share,
                'launch',
                'nav2.launch.py'
            )
        )
    )

    return LaunchDescription([
        nav2_launch
    ])
