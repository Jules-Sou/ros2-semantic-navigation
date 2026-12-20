# Lancement de Nav2 avec une carte enregistrée et AMCL.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    navigation_share = get_package_share_directory(
        'mobile_robot_navigation'
    )

    nav2_share = get_package_share_directory(
        'nav2_bringup'
    )

    default_map = os.path.join(
        navigation_share, 'maps', 'indoor_map_complete.yaml'
    )

    default_params = os.path.join(
        navigation_share, 'config', 'nav2_params.yaml'
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                nav2_share, 'launch', 'bringup_launch.py'
            )
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': 'true',
            'autostart': 'true',
            'slam': 'False',
            'use_composition': 'False',
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=default_map
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params
        ),
        nav2_bringup
    ])
