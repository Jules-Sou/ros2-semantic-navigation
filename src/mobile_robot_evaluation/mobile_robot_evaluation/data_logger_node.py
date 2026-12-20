#!/usr/bin/env python3

"""Collecte expérimentale commune aux configurations N1, N2 et N3."""

import csv
import math
import time
from pathlib import Path

import psutil
import rclpy
from rclpy.executors import ExternalShutdownException

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String, Float32
from .collision_monitor import CollisionMonitor
from .geometry_metrics import (
    human_clearance,
    table_clearance,
    minimum_clearance
)


class DataLogger(Node):

    def __init__(self):
        super().__init__('data_logger_node')

        # Paramètres de collecte.
        self.declare_parameter('run_id', 'test_001')
        self.declare_parameter('navigation_level', 'N1')
        self.declare_parameter('scenario', 'S1')
        self.declare_parameter('repetition', 1)
        self.declare_parameter('sampling_rate', 10.0)
        self.declare_parameter(
            'output_directory',
            str(Path.home() / 'memoire/resultats/campagne')
        )

        self.run_id = self.get_parameter('run_id').value
        self.level = self.get_parameter('navigation_level').value
        self.scenario = self.get_parameter('scenario').value
        self.repetition = self.get_parameter('repetition').value
        rate = self.get_parameter('sampling_rate').value

        self.start_time = time.monotonic()
        self.sim_time = math.nan
        self.models = {}

        self.odom_speed = math.nan
        self.cmd_linear = math.nan
        self.cmd_angular = math.nan
        self.behavior = 'N/A'
        self.speed_factor = math.nan

        self.cpu = math.nan
        self.ram = math.nan
        self.samples = 0

        # Préparer le fichier de données.
        output = Path(
            self.get_parameter('output_directory').value
        ) / self.level / self.scenario / self.run_id

        output.mkdir(parents=True, exist_ok=True)

        self.ready_path = output / 'logger_ready'
        self.ready = False

        self.csv_path = output / 'raw_data.csv'
        self.file = self.csv_path.open(
            'x', newline='', encoding='utf-8'
        )

        self.writer = csv.writer(self.file)

        self.writer.writerow([
            'run_id', 'navigation_level', 'scenario',
            'repetition', 'wall_time_s', 'sim_time_s',
            'robot_x', 'robot_y', 'robot_yaw',
            'robot_speed', 'odom_speed',
            'cmd_linear', 'cmd_angular',
            'human_x', 'human_y',
            'table_x', 'table_y',
            'human_center_distance',
            'table_center_distance',
            'human_clearance_m',
            'table_clearance_m',
            'min_obstacle_distance_m',
            'behavior_state', 'speed_factor',
            'cpu_percent', 'ram_mb'
        ])

        # Instrumentation des collisions physiques.
        self.collision_monitor = CollisionMonitor(self, output)

        # Abonnements communs aux trois configurations.
        self.create_subscription(
            ModelStates, '/gazebo/model_states',
            self.models_callback, qos_profile_sensor_data
        )

        self.create_subscription(
            Odometry, '/odom',
            self.odom_callback, qos_profile_sensor_data
        )

        self.create_subscription(
            Twist, '/cmd_vel',
            self.cmd_callback, qos_profile_sensor_data
        )

        self.create_subscription(
            Clock, '/clock',
            self.clock_callback, qos_profile_sensor_data
        )

        # Abonnements spécifiques à N3.
        if self.level == 'N3':
            self.create_subscription(
                String, '/semantic/behavior_state',
                self.behavior_callback, 10
            )

            self.create_subscription(
                Float32, '/semantic/speed_factor',
                self.factor_callback, 10
            )

        # Initialisation des mesures informatiques.
        psutil.cpu_percent(interval=None)

        self.create_timer(1.0, self.resources_callback)
        self.create_timer(1.0 / rate, self.record_sample)

        self.get_logger().info(
            f'Collecte initialisée : {self.csv_path}'
        )

    @staticmethod
    def yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def models_callback(self, msg):
        self.models = {
            name: (pose, twist)
            for name, pose, twist in zip(
                msg.name, msg.pose, msg.twist
            )
        }

    def odom_callback(self, msg):
        v = msg.twist.twist.linear
        self.odom_speed = math.hypot(v.x, v.y)

    def cmd_callback(self, msg):
        self.cmd_linear = msg.linear.x
        self.cmd_angular = msg.angular.z

    def clock_callback(self, msg):
        self.sim_time = (
            msg.clock.sec + msg.clock.nanosec * 1e-9
        )

    def behavior_callback(self, msg):
        self.behavior = msg.data

    def factor_callback(self, msg):
        self.speed_factor = msg.data

    def resources_callback(self):
        self.cpu = psutil.cpu_percent(interval=None)
        self.ram = psutil.virtual_memory().used / 1e6

    def position(self, name):
        if name not in self.models:
            return math.nan, math.nan

        pose, _ = self.models[name]
        return pose.position.x, pose.position.y

    def record_sample(self):
        if 'mobile_robot' not in self.models:
            return

        if not math.isfinite(self.sim_time):
            return

        pose, twist = self.models['mobile_robot']

        x = pose.position.x
        y = pose.position.y
        yaw = self.yaw_from_quaternion(pose.orientation)

        speed = math.hypot(
            twist.linear.x, twist.linear.y
        )

        hx, hy = self.position('human_collision_proxy')
        tx, ty = self.position('table_01')

        human_distance = math.hypot(x - hx, y - hy)
        table_distance = math.hypot(x - tx, y - ty)

        table_yaw = math.nan

        if 'table_01' in self.models:
            table_pose, _ = self.models['table_01']
            table_yaw = self.yaw_from_quaternion(
                table_pose.orientation
            )

        human_gap = human_clearance(x, y, hx, hy)

        table_gap = table_clearance(
            x, y, tx, ty, table_yaw
        )

        min_gap = minimum_clearance(
            human_gap, table_gap
        )

        self.writer.writerow([
            self.run_id, self.level, self.scenario,
            self.repetition,
            time.monotonic() - self.start_time,
            self.sim_time,
            x, y, yaw, speed,
            self.odom_speed,
            self.cmd_linear, self.cmd_angular,
            hx, hy, tx, ty,
            human_distance, table_distance,
            human_gap, table_gap, min_gap,
            self.behavior, self.speed_factor,
            self.cpu, self.ram
        ])

        self.samples += 1

        # Confirmer la disponibilite des donnees essentielles.
        if (
            not self.ready
            and self.samples >= 10
            and all(map(math.isfinite, (
                self.sim_time,
                self.odom_speed,
                self.cpu,
                self.ram,
                hx, hy, tx, ty
            )))
            and (
                self.level != 'N3'
                or (
                    self.behavior != 'N/A'
                    and math.isfinite(self.speed_factor)
                )
            )
        ):
            self.file.flush()
            self.ready_path.touch(exist_ok=False)
            self.ready = True

            self.get_logger().info(
                'Collecteur pret pour la mission.'
            )

        # Sauvegarde périodique pour limiter les pertes.
        if self.samples % 10 == 0:
            self.file.flush()

    def close(self):
        self.collision_monitor.close()
        self.file.flush()
        self.file.close()

        print(
            f'Collecte terminée : {self.samples} échantillons'
        )


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = DataLogger()
        stop_path = node.csv_path.parent / 'stop_logger'

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)

            if stop_path.exists():
                break

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        if node is not None:
            node.close()
            node.destroy_node()

        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
