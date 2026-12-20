# Lancement de SLAM Toolbox pour le robot mobile personnalisé.

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    package_dir = get_package_share_directory(
        'mobile_robot_navigation'
    )

    slam_config = os.path.join(
        package_dir,
        'config',
        'slam_params.yaml'
    )

    slam_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config],
    )

    return LaunchDescription([
        slam_node
    ])
