#!/usr/bin/env python3

"""Gestion automatisée des missions expérimentales N1, N2 et N3."""

import json
import math
import time
from pathlib import Path

import rclpy

from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from gazebo_msgs.msg import ModelStates
from nav2_msgs.action import FollowWaypoints
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Trigger, SetBool


class MissionManager(Node):

    WAYPOINTS = [
        (3.1896, -0.3246),
        (2.6305, -1.6432),
        (-2.2865, -0.6907),
        (-4.8190, -2.1925)
    ]

    def __init__(self):
        super().__init__('mission_manager_node')

        # Identification de l'expérience.
        self.declare_parameter('run_id', 'test_001')
        self.declare_parameter('navigation_level', 'N1')
        self.declare_parameter('scenario', 'S1')
        self.declare_parameter('repetition', 1)

        self.declare_parameter(
            'output_directory',
            str(Path.home() / 'memoire/resultats/campagne')
        )

        self.declare_parameter(
            'actor_start_service', '/human_actor/start'
        )

        self.declare_parameter(
            'actor_reset_service', '/human_actor/reset'
        )

        self.declare_parameter('mission_timeout', 600.0)

        self.run_id = self.get_parameter('run_id').value
        self.level = self.get_parameter('navigation_level').value
        self.scenario = self.get_parameter('scenario').value
        self.repetition = self.get_parameter('repetition').value

        self.directory = Path(
            self.get_parameter('output_directory').value
        ) / self.level / self.scenario / self.run_id

        self.directory.mkdir(parents=True, exist_ok=True)

        self.pending_path = self.directory / 'mission_result.pending.json'

        if self.pending_path.exists() or (
            self.directory / 'mission_result.json'
        ).exists():
            raise RuntimeError('Identifiant de mission déjà utilisé.')

        self.sim_time = None
        self.robot_pose = None
        self.robot_pose_update = None

        self.p0_publisher = self.create_publisher(
            Twist, '/cmd_vel_p0', 10
        )

        self.positioning_client = self.create_client(
            SetBool,
            '/cmd_vel_safety/set_positioning'
        )

        self.create_subscription(
            ModelStates,
            '/gazebo/model_states',
            self.robot_state_callback,
            10
        )
        self.start_sim_time = None
        self.start_wall_time = None

        self.current_waypoint = 0
        self.actor_requested = False
        self.actor_started = False
        self.actor_start_sim_time = None
        self.actor_error = None

        self.finished = False
        self.goal_handle = None

        # Interface de navigation.
        self.action_client = ActionClient(
            self, FollowWaypoints, '/follow_waypoints'
        )

        # Interfaces de contrôle de l'acteur.
        self.actor_start_client = self.create_client(
            Trigger,
            self.get_parameter('actor_start_service').value
        )

        self.actor_reset_client = self.create_client(
            Trigger,
            self.get_parameter('actor_reset_service').value
        )

        self.create_subscription(
            Clock, '/clock',
            self.clock_callback,
            qos_profile_sensor_data
        )

    def robot_state_callback(self, msg):

        if 'mobile_robot' not in msg.name:
            self.robot_pose = None
            return

        i = msg.name.index('mobile_robot')

        p = msg.pose[i].position
        q = msg.pose[i].orientation
        v = msg.twist[i].linear

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        self.robot_pose = (
            p.x,
            p.y,
            yaw,
            math.hypot(v.x, v.y)
        )

        self.robot_pose_update = time.monotonic()

    def set_positioning_mode(self, enabled):

        if not self.positioning_client.wait_for_service(
            timeout_sec=5.0
        ):
            raise RuntimeError(
                'Service de positionnement indisponible.'
            )

        request = SetBool.Request()
        request.data = enabled

        response = self.wait_future(
            self.positioning_client.call_async(request),
            timeout=5.0
        )

        if response is None or not response.success:
            raise RuntimeError(
                'Changement du mode de commande impossible.'
            )

        self.get_logger().info(
            f'Mode de commande : {response.message}'
        )

    def correct_initial_pose(self):

        target_x = 2.0
        target_y = 0.0
        target_yaw = -math.pi / 2

        self.robot_pose = None

        deadline = time.monotonic() + 3.0

        while rclpy.ok() and self.robot_pose is None:

            rclpy.spin_once(self, timeout_sec=0.05)

            if time.monotonic() >= deadline:
                raise RuntimeError(
                    'Position initiale indisponible.'
                )

        if not rclpy.ok() or self.robot_pose is None:
            raise RuntimeError('Positionnement interrompu.')

        x, y, yaw, speed = self.robot_pose

        if not all(math.isfinite(v) for v in self.robot_pose):
            raise RuntimeError('Position initiale non finie.')

        initial_error = math.hypot(
            target_x - x,
            target_y - y
        )

        self.get_logger().info(
            f'P0 avant correction : '
            f'x={x:.4f}, y={y:.4f}, '
            f'erreur={initial_error:.4f} m'
        )

        deadline = time.monotonic() + 60.0
        stable_since = None

        try:

            while rclpy.ok() and time.monotonic() < deadline:

                rclpy.spin_once(self, timeout_sec=0.02)

                if (
                    self.robot_pose is None
                    or self.robot_pose_update is None
                    or time.monotonic()
                    - self.robot_pose_update > 0.5
                ):
                    raise RuntimeError(
                        'Donnees de positionnement perimees.'
                    )

                x, y, yaw, speed = self.robot_pose

                if not all(
                    math.isfinite(v) for v in self.robot_pose
                ):
                    raise RuntimeError(
                        'Donnees de positionnement non finies.'
                    )

                dx = target_x - x
                dy = target_y - y

                error = math.hypot(dx, dy)

                yaw_error = abs(math.atan2(
                    math.sin(target_yaw - yaw),
                    math.cos(target_yaw - yaw)
                ))

                lateral_error = (
                    -dx * math.sin(yaw)
                    + dy * math.cos(yaw)
                )

                if yaw_error > 0.05:
                    raise RuntimeError(
                        'Orientation hors tolerance.'
                    )

                if abs(lateral_error) > 0.01:
                    raise RuntimeError(
                        'Ecart lateral trop important.'
                    )

                command = Twist()

                if error <= 0.015:

                    if speed <= 0.01:

                        if stable_since is None:
                            stable_since = time.monotonic()

                        if time.monotonic() - stable_since >= 0.5:

                            self.p0_publisher.publish(Twist())

                            self.get_logger().info(
                                f'P0 corrige : '
                                f'x={x:.4f}, y={y:.4f}, '
                                f'erreur={error:.4f} m'
                            )

                            return

                    else:
                        stable_since = None

                else:

                    stable_since = None

                    longitudinal_error = (
                        dx * math.cos(yaw)
                        + dy * math.sin(yaw)
                    )

                    command.linear.x = max(
                        -0.10,
                        min(0.10, 1.5 * longitudinal_error)
                    )

                self.p0_publisher.publish(command)

                time.sleep(0.03)

            raise RuntimeError(
                'Delai de correction P0 depasse.'
            )

        finally:

            if rclpy.ok():

                for _ in range(5):
                    self.p0_publisher.publish(Twist())
                    time.sleep(0.05)

    def verify_initial_pose(self):

        target_x = 2.0
        target_y = 0.0
        target_yaw = -math.pi / 2

        position_tolerance = 0.05
        yaw_tolerance = 0.05
        speed_tolerance = 0.01

        self.robot_pose = None
        deadline = time.monotonic() + 3.0

        while rclpy.ok():

            rclpy.spin_once(self, timeout_sec=0.05)

            if (
                self.robot_pose is not None
                and self.robot_pose_update is not None
                and time.monotonic() - self.robot_pose_update <= 0.2
            ):
                break

            if time.monotonic() >= deadline:
                raise RuntimeError(
                    'P0 : donnees Gazebo indisponibles.'
                )

        if not rclpy.ok() or self.robot_pose is None:
            raise RuntimeError('Controle P0 interrompu.')

        x, y, yaw, speed = self.robot_pose

        if not all(math.isfinite(v) for v in self.robot_pose):
            raise RuntimeError('P0 : donnees non finies.')

        position_error = math.hypot(
            x - target_x,
            y - target_y
        )

        yaw_error = abs(math.atan2(
            math.sin(yaw - target_yaw),
            math.cos(yaw - target_yaw)
        ))

        accepted = (
            position_error <= position_tolerance
            and yaw_error <= yaw_tolerance
            and speed <= speed_tolerance
        )

        report = {
            'run_id': self.run_id,
            'navigation_level': self.level,
            'scenario': self.scenario,
            'repetition': self.repetition,
            'reference_frame': 'gazebo_world',
            'sim_time_s': self.sim_time,
            'target_x_m': target_x,
            'target_y_m': target_y,
            'target_yaw_rad': target_yaw,
            'robot_x_m': x,
            'robot_y_m': y,
            'robot_yaw_rad': yaw,
            'robot_speed_m_s': speed,
            'position_error_m': position_error,
            'yaw_error_rad': yaw_error,
            'position_tolerance_m': position_tolerance,
            'yaw_tolerance_rad': yaw_tolerance,
            'speed_tolerance_m_s': speed_tolerance,
            'accepted': accepted
        }

        with (self.directory / 'initial_pose.json').open('x') as f:
            json.dump(report, f, indent=4, allow_nan=False)

        self.get_logger().info(
            f'P0 : x={x:.4f}, y={y:.4f}, '
            f'yaw={yaw:.4f}, vitesse={speed:.4f}, '
            f'erreur={position_error:.4f} m'
        )

        if not accepted:
            raise RuntimeError(
                'P0_REJECTED : conditions initiales non conformes.'
            )

        self.get_logger().info('P0_ACCEPTED')

    def clock_callback(self, msg):
        self.sim_time = (
            msg.clock.sec + msg.clock.nanosec * 1e-9
        )

    def wait_future(self, future, timeout=10.0):
        rclpy.spin_until_future_complete(
            self, future, timeout_sec=timeout
        )

        if not future.done():
            raise TimeoutError('Délai de réponse dépassé.')

        return future.result()

    def wait_logger_ready(self):

        ready_path = self.directory / 'logger_ready'
        deadline = time.monotonic() + 60.0

        while rclpy.ok():

            if ready_path.exists():

                self.get_logger().info(
                    'Disponibilite du collecteur confirmee.'
                )

                return

            if time.monotonic() >= deadline:
                raise TimeoutError(
                    'Collecteur indisponible apres 60 secondes.'
                )

            rclpy.spin_once(self, timeout_sec=0.2)

        raise RuntimeError('Arret ROS pendant la preparation.')

    def prepare(self):

        self.wait_logger_ready()

        if self.scenario not in ('S1', 'S2'):
            raise ValueError('Scénario invalide.')

        if self.level not in ('N1', 'N2', 'N3'):
            raise ValueError('Niveau de navigation invalide.')

        self.get_logger().info(
            'Attente du serveur FollowWaypoints...'
        )

        if not self.action_client.wait_for_server(
            timeout_sec=60.0
        ):
            raise RuntimeError('Serveur de navigation indisponible.')

        # Attendre une horloge de simulation valide.
        deadline = time.monotonic() + 30.0

        while self.sim_time is None:
            rclpy.spin_once(self, timeout_sec=0.2)

            if time.monotonic() > deadline:
                raise RuntimeError('Horloge Gazebo indisponible.')

        # Réinitialiser l'acteur avant chaque mission.
        if not self.actor_reset_client.wait_for_service(
            timeout_sec=10.0
        ):
            raise RuntimeError('Service reset acteur indisponible.')

        response = self.wait_future(
            self.actor_reset_client.call_async(
                Trigger.Request()
            )
        )

        if not response.success:
            raise RuntimeError(response.message)

        if self.scenario == 'S2':
            if not self.actor_start_client.wait_for_service(
                timeout_sec=10.0
            ):
                raise RuntimeError(
                    'Service start acteur indisponible.'
                )

        self.get_logger().info('Préparation terminée.')

    def build_goal(self):

        goal = FollowWaypoints.Goal()

        for x, y in self.WAYPOINTS:

            pose = PoseStamped()
            pose.header.frame_id = 'map'

            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0

            pose.pose.orientation.w = 1.0

            goal.poses.append(pose)

        return goal

    def feedback_callback(self, feedback):

        index = feedback.feedback.current_waypoint

        if index != self.current_waypoint:
            self.current_waypoint = index

            self.get_logger().info(
                f'Déplacement vers P{index + 1}'
            )

        # Déclencher l'acteur pendant P2 -> P3.
        if (
            self.scenario == 'S2'
            and index == 2
            and not self.actor_requested
        ):
            self.actor_requested = True

            future = self.actor_start_client.call_async(
                Trigger.Request()
            )

            future.add_done_callback(
                self.actor_response_callback
            )

    def actor_response_callback(self, future):

        try:
            response = future.result()

            if response.success:
                self.actor_started = True
                self.actor_start_sim_time = self.sim_time

                self.get_logger().info(
                    'Acteur humain déclenché.'
                )

            else:
                self.actor_error = response.message

        except Exception as exc:
            self.actor_error = str(exc)

    def save_result(self, status, missed):

        end_sim_time = self.sim_time
        wall_duration = time.monotonic() - self.start_wall_time

        # Le nombre exact de waypoints atteints est connu
        # lorsque l'action termine avec SUCCEEDED.
        reached = (
            len(self.WAYPOINTS) - len(set(missed))
            if status == 'SUCCEEDED'
            else None
        )

        navigation_failure = status in (
            'ABORTED',
            'TIMEOUT'
        )

        if status in ('REJECTED', 'CANCELED', 'UNKNOWN'):
            valid_scenario = False

        elif self.scenario == 'S1':
            valid_scenario = True

        elif self.scenario == 'S2':

            valid_scenario = (
                self.actor_started
                or (
                    navigation_failure
                    and not self.actor_requested
                    and self.current_waypoint < 2
                )
            )

            if self.actor_error:
                valid_scenario = False

        else:
            valid_scenario = False

        result = {
            'run_id': self.run_id,
            'navigation_level': self.level,
            'scenario': self.scenario,
            'repetition': self.repetition,
            'status': status,
            'waypoints_reached': reached,
            'missed_waypoints': missed,
            'last_waypoint_index': self.current_waypoint,
            'start_sim_time': self.start_sim_time,
            'end_sim_time': end_sim_time,
            'wall_duration': wall_duration,
            'actor_requested': self.actor_requested,
            'actor_started': self.actor_started,
            'actor_start_sim_time': self.actor_start_sim_time,
            'actor_error': self.actor_error,
            'valid_scenario': valid_scenario,
            'collision_count': -1
        }

        # Résultat provisoire : le fichier définitif sera
        # créé après fermeture du fichier de collecte.
        with self.pending_path.open(
            'x', encoding='utf-8'
        ) as file:
            json.dump(result, file, indent=4)

        self.finished = True

        self.get_logger().info(
            f'Mission terminée : {status}'
        )

        self.get_logger().info(
            f'Résultat provisoire : {self.pending_path}'
        )

    def execute(self):

        self.prepare()

        self.set_positioning_mode(True)

        self.correct_initial_pose()

        self.verify_initial_pose()

        self.set_positioning_mode(False)

        self.start_sim_time = self.sim_time
        self.start_wall_time = time.monotonic()

        goal_future = self.action_client.send_goal_async(
            self.build_goal(),
            feedback_callback=self.feedback_callback
        )

        self.goal_handle = self.wait_future(goal_future)

        if not self.goal_handle.accepted:
            self.save_result('REJECTED', [])
            return

        self.get_logger().info('Mission P1 -> P4 acceptée.')

        result_future = self.goal_handle.get_result_async()

        timeout = self.get_parameter('mission_timeout').value
        timed_out = False

        while rclpy.ok() and not result_future.done():

            rclpy.spin_once(self, timeout_sec=0.2)

            if time.monotonic() - self.start_wall_time > timeout:
                timed_out = True
                break

        if timed_out:

            self.get_logger().warning(
                'Durée maximale dépassée : annulation.'
            )

            self.wait_future(
                self.goal_handle.cancel_goal_async()
            )

            rclpy.spin_until_future_complete(
                self, result_future, timeout_sec=15.0
            )

            if not result_future.done():
                raise RuntimeError(
                    'Arrêt de la navigation non confirmé.'
                )

        if not result_future.done():
            raise RuntimeError('Résultat de navigation indisponible.')

        response = result_future.result()

        statuses = {
            GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_ABORTED: 'ABORTED',
            GoalStatus.STATUS_CANCELED: 'CANCELED'
        }

        status = (
            'TIMEOUT' if timed_out
            else statuses.get(response.status, 'UNKNOWN')
        )

        missed = list(response.result.missed_waypoints)

        self.save_result(status, missed)


def main(args=None):

    rclpy.init(args=args)
    node = MissionManager()

    try:
        node.execute()

    except KeyboardInterrupt:
        if node.goal_handle is not None and not node.finished:
            try:
                node.wait_future(
                    node.goal_handle.cancel_goal_async()
                )
            except Exception:
                pass

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
