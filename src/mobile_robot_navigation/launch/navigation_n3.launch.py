#!/usr/bin/env python3

"""Navigation N3 : Nav2 avec sortie dédiée à la couche sémantique."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration

from ament_index_python.packages import (
    get_package_share_directory,
)


def generate_launch_description():

    navigation_share = get_package_share_directory(
        "mobile_robot_navigation"
    )

    nav2_share = get_package_share_directory(
        "nav2_bringup"
    )

    default_map = os.path.join(
        navigation_share,
        "maps",
        "indoor_map_complete.yaml",
    )

    default_params = os.path.join(
        navigation_share,
        "config",
        "nav2_n3_params.yaml",
    )

    map_file = LaunchConfiguration("map")
    params_file = LaunchConfiguration("params_file")

    common_arguments = {
        "use_sim_time": "true",
        "autostart": "true",
        "use_composition": "False",
        "params_file": params_file,
    }

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                nav2_share,
                "launch",
                "localization_launch.py",
            )
        ),
        launch_arguments={
            **common_arguments,
            "map": map_file,
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                navigation_share,
                "launch",
                "navigation_n3_nav2.launch.py",
            )
        ),
        launch_arguments=common_arguments.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "map",
            default_value=default_map,
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=default_params,
        ),
        localization,
        navigation,
    ])
