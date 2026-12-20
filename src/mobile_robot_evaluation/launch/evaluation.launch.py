"""Lancement coordonne des composants d'evaluation."""

from pathlib import Path
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    TimerAction,
    OpaqueFunction,
    EmitEvent
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown, matches_action
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import signal


def launch_setup(context):

    # Identification commune de la mission.
    run_id = LaunchConfiguration('run_id').perform(context)
    level = LaunchConfiguration('navigation_level').perform(context)
    scenario = LaunchConfiguration('scenario').perform(context)
    repetition = int(
        LaunchConfiguration('repetition').perform(context)
    )

    output = LaunchConfiguration(
        'output_directory'
    ).perform(context)

    if level not in ('N1', 'N2', 'N3'):
        raise ValueError('Niveau de navigation invalide.')

    if scenario not in ('S1', 'S2'):
        raise ValueError('Scenario invalide.')

    if not run_id or Path(run_id).name != run_id or run_id in ('.', '..'):
        raise ValueError('Identifiant de mission invalide.')

    directory = Path(output) / level / scenario / run_id

    if directory.exists():
        raise RuntimeError(
            f'Repertoire de mission deja existant : {directory}'
        )

    config = os.path.join(
        get_package_share_directory('mobile_robot_evaluation'),
        'config',
        'evaluation_params.yaml'
    )

    parameters = {
        'run_id': ParameterValue(run_id, value_type=str),
        'navigation_level': level,
        'scenario': scenario,
        'repetition': repetition,
        'output_directory': output
    }

    state = {
        'mission_finished': False,
        'mission_ok': False
    }

    # Noeud de collecte.
    logger = Node(
        package='mobile_robot_evaluation',
        executable='data_logger_node',
        name='data_logger_node',
        parameters=[config, parameters],
        output='screen'
    )

    # Noeud de calcul.
    metrics = Node(
        package='mobile_robot_evaluation',
        executable='metrics_node',
        name='metrics_node',
        parameters=[config, parameters],
        output='screen'
    )

    # Gestionnaire de mission.
    manager = Node(
        package='mobile_robot_evaluation',
        executable='mission_manager_node',
        name='mission_manager_node',
        parameters=[config, parameters],
        output='screen'
    )

    def on_mission_exit(event, context):

        state['mission_finished'] = True
        state['mission_ok'] = event.returncode == 0

        if not state['mission_ok']:
            return [
                EmitEvent(
                    event=Shutdown(
                        reason='Echec du gestionnaire de mission'
                    )
                )
            ]

        # Demander un arret volontaire du collecteur.
        (directory / 'stop_logger').touch()

        print(
            '[EVALUATION] Fermeture volontaire demandee.',
            flush=True
        )

        return []

    def on_logger_exit(event, context):

        pending = directory / 'mission_result.pending.json'
        final = directory / 'mission_result.json'
        raw = directory / 'raw_data.csv'

        # Ne valider le resultat qu'apres fermeture du CSV.
        if (
            state['mission_finished']
            and state['mission_ok']
            and event.returncode == 0
            and pending.exists()
            and raw.exists()
            and not final.exists()
        ):
            pending.rename(final)

            print(
                f'[EVALUATION] Resultat valide : {final}',
                flush=True
            )

            return []

        return [
            EmitEvent(
                event=Shutdown(
                    reason='Collecte ou mission incomplete'
                )
            )
        ]

    return [

        RegisterEventHandler(
            OnProcessExit(
                target_action=manager,
                on_exit=on_mission_exit
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=logger,
                on_exit=on_logger_exit
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=metrics,
                on_exit=[
                    EmitEvent(
                        event=Shutdown(
                            reason='Fin du processus de calcul'
                        )
                    )
                ]
            )
        ),

        logger,
        metrics,

        # Laisser le collecteur demarrer avant la mission.
        TimerAction(
            period=5.0,
            actions=[manager]
        )
    ]


def generate_launch_description():

    return LaunchDescription([

        DeclareLaunchArgument(
            'run_id', default_value='test_001'
        ),

        DeclareLaunchArgument(
            'navigation_level', default_value='N1'
        ),

        DeclareLaunchArgument(
            'scenario', default_value='S1'
        ),

        DeclareLaunchArgument(
            'repetition', default_value='1'
        ),

        DeclareLaunchArgument(
            'output_directory',
            default_value=str(
                Path.home() / 'memoire/resultats/campagne'
            )
        ),

        OpaqueFunction(function=launch_setup)
    ])
