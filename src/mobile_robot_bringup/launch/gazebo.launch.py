#!/usr/bin/env python3

"""
MÉMOIRE MASTER — Lancement de la simulation Gazebo Classic.

Fonctions :
1. Charger le monde intérieur.
2. Générer la description URDF à partir du Xacro.
3. Publier la description et les transformations du robot.
4. Insérer le robot dans Gazebo.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # --------------------------------------------------------
    # 1. Localisation des packages
    # --------------------------------------------------------

    description_share = get_package_share_directory(
        'mobile_robot_description'
    )

    gazebo_world_share = get_package_share_directory(
        'mobile_robot_gazebo'
    )

    gazebo_ros_share = get_package_share_directory(
        'gazebo_ros'
    )

    # --------------------------------------------------------
    # 2. Chemins des fichiers
    # --------------------------------------------------------

    # Modèle sélectionnable : N1 par défaut, variante N2 sur demande.
    xacro_file = LaunchConfiguration('robot_model')

    world_file = LaunchConfiguration('world')

    default_world = os.path.join(
        gazebo_world_share,
        'worlds',
        'indoor_experimental.world'
    )

    gazebo_launch_file = os.path.join(
        gazebo_ros_share,
        'launch',
        'gazebo.launch.py'
    )

    # --------------------------------------------------------
    # 3. Lancement de Gazebo Classic
    # --------------------------------------------------------

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            gazebo_launch_file
        ),
        launch_arguments={
            'world': world_file,
            'verbose': 'true',
            'gui': LaunchConfiguration('gui'),
        }.items()
    )

    # --------------------------------------------------------
    # 4. Génération de la description du robot
    # --------------------------------------------------------

    robot_description = ParameterValue(
        Command([
            'xacro ',
            xacro_file
        ]),
        value_type=str
    )

    # --------------------------------------------------------
    # 5. Publication de la description et des TF
    # --------------------------------------------------------

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_description,
                'use_sim_time': True,
            }
        ]
    )

    # --------------------------------------------------------
    # 6. Insertion du robot dans le monde
    # --------------------------------------------------------

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_mobile_robot',
        output='screen',
        arguments=[
            '-entity', 'mobile_robot',
            '-topic', 'robot_description',
            '-x', '2.0',
            '-y', '0',
            '-z', '0.20',
            '-Y', '-1.57079632679',
        ]
    )

    # --------------------------------------------------------
    # 7. Sécurisation des commandes de vitesse
    # --------------------------------------------------------

    cmd_vel_safety = Node(
        package='mobile_robot_bringup',
        executable='cmd_vel_safety',
        name='cmd_vel_safety',
        output='screen'
    )

    # --------------------------------------------------------
    # 8. Description du lancement
    # --------------------------------------------------------

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=default_world,
            description='Chemin du monde Gazebo à charger'
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Activer ou désactiver l interface graphique Gazebo'
        ),
        DeclareLaunchArgument(
            'robot_model',
            default_value=os.path.join(
                description_share,
                'urdf',
                'mobile_robot.urdf.xacro'
            ),
            description='Chemin du modèle Xacro à charger'
        ),
        gazebo,
        robot_state_publisher,
        spawn_robot,
        cmd_vel_safety,
    ])