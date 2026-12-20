# Ce fichier lance la chaîne minimale de visualisation du robot :
# Xacro → robot_description → joint_state_publisher
# → robot_state_publisher → RViz2.

import os

from ament_index_python.packages import get_package_share_directory

from launch_ros.parameter_descriptions import ParameterValue
from launch import LaunchDescription
from launch.substitutions import Command

from launch_ros.actions import Node


def generate_launch_description():

    # Nom du package ROS2
    package_name = 'mobile_robot_description'

    # Recherche du dossier installé du package
    package_share = get_package_share_directory(package_name)

    # Chemin vers le modèle Xacro
    xacro_file = os.path.join(
        package_share,
        'urdf',
        'mobile_robot.urdf.xacro'
    )

    # Chemin vers la configuration RViz
    rviz_config = os.path.join(
        package_share,
        'rviz',
        'mobile_robot.rviz'
    )

    # Interpréter explicitement la sortie Xacro comme une chaîne URDF.
    robot_description = ParameterValue(
        Command([
            'xacro ',
            xacro_file
        ]),
        value_type=str
    )

    # Publication des états des articulations
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen'
    )

    # Publication des transformations TF du robot
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_description
            }
        ]
    )

    # Lancement de RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config]
    )

    return LaunchDescription([
        joint_state_publisher,
        robot_state_publisher,
        rviz_node
    ])