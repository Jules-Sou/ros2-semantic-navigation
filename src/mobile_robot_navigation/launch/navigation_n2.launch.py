# Navigation N2 : LiDAR + caméra RGB-D + Nav2.
# Permet de sélectionner une configuration expérimentale.

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    navigation_share = get_package_share_directory(
        'mobile_robot_navigation'
    )

    default_params = os.path.join(
        navigation_share,
        'config',
        'nav2_n2_params.yaml'
    )

    params_argument = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Fichier de configuration Nav2 pour N2'
    )

    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                navigation_share,
                'launch',
                'nav2.launch.py'
            )
        ),
        launch_arguments={
            'params_file': LaunchConfiguration('params_file')
        }.items()
    )

    return LaunchDescription([
        params_argument,
        nav2_launch
    ])
