#!/usr/bin/env python3

"""Calcul des indicateurs expérimentaux d'une mission."""

import csv
import json
import math
from pathlib import Path
from statistics import mean

import rclpy
from rclpy.node import Node

from mobile_robot_interfaces.msg import NavigationMetrics


class MetricsNode(Node):

    def __init__(self):
        super().__init__('metrics_node')

        # Paramètres d'identification et de localisation des données.
        self.declare_parameter('run_id', 'test_001')
        self.declare_parameter('navigation_level', 'N1')
        self.declare_parameter('scenario', 'S1')
        self.declare_parameter('repetition', 1)

        self.declare_parameter(
            'output_directory',
            str(Path.home() / 'memoire/resultats/campagne')
        )

        self.run_id = self.get_parameter('run_id').value
        self.level = self.get_parameter('navigation_level').value
        self.scenario = self.get_parameter('scenario').value
        self.repetition = self.get_parameter('repetition').value

        self.directory = Path(
            self.get_parameter('output_directory').value
        ) / self.level / self.scenario / self.run_id

        self.publisher = self.create_publisher(
            NavigationMetrics,
            '/evaluation/metrics',
            10
        )

        self.completed = False

        # Attendre la clôture de la mission.
        self.timer = self.create_timer(
            1.0, self.process_mission
        )

        self.get_logger().info(
            f'En attente des résultats : {self.run_id}'
        )

    @staticmethod
    def number(row, key):
        try:
            return float(row[key])
        except (KeyError, ValueError, TypeError):
            return math.nan

    @classmethod
    def valid_values(cls, rows, key):
        values = [cls.number(row, key) for row in rows]
        return [v for v in values if math.isfinite(v)]

    @staticmethod
    def average(values):
        return mean(values) if values else math.nan

    @classmethod
    def traveled_distance(cls, rows):
        distance = 0.0
        previous = None
        segments = 0

        for row in rows:
            x = cls.number(row, 'robot_x')
            y = cls.number(row, 'robot_y')

            if not (math.isfinite(x) and math.isfinite(y)):
                previous = None
                continue

            if previous is not None:
                distance += math.hypot(
                    x - previous[0],
                    y - previous[1]
                )
                segments += 1

            previous = (x, y)

        return distance if segments else math.nan


    def count_collisions(self, start, end):
        """Compter les episodes intersectant la mission."""

        events_path = self.directory / 'collision_events.csv'
        status_path = self.directory / 'collision_status.json'

        if not events_path.exists() or not status_path.exists():
            return -1

        with status_path.open(encoding='utf-8') as file:
            status = json.load(file)

        if not status.get('all_sensors_received', False):
            self.get_logger().warning(
                'Instrumentation des contacts non confirmee.'
            )
            return -1

        # Verifier la couverture temporelle des capteurs.
        tolerance = 0.5

        for sensor in status['messages_received']:

            first = status.get(
                'first_stamp', {}
            ).get(sensor, math.inf)

            last = status.get(
                'last_stamp', {}
            ).get(sensor, -math.inf)

            gap = status.get(
                'max_gap_s', {}
            ).get(sensor, math.inf)

            if (
                first > start + tolerance
                or last < end - tolerance
                or gap > tolerance
            ):
                self.get_logger().warning(
                    f'Couverture de contacts insuffisante : {sensor}'
                )
                return -1

        with events_path.open(
            newline='', encoding='utf-8'
        ) as file:
            events = list(csv.DictReader(file))

        events.sort(
            key=lambda event: float(event['sim_time_s'])
        )

        merge_gap = 0.10

        active = {}
        intervals = {}

        for event in events:

            stamp = float(event['sim_time_s'])
            obstacle = event['obstacle']

            if event['event'] == 'START':
                active.setdefault(obstacle, stamp)

            elif event['event'] == 'END':

                if obstacle in active:
                    begin = active.pop(obstacle)

                    intervals.setdefault(
                        obstacle, []
                    ).append((begin, stamp))

        for obstacle, begin in active.items():
            intervals.setdefault(
                obstacle, []
            ).append((begin, math.inf))

        count = 0

        for obstacle, episodes in intervals.items():

            episodes.sort()
            merged = []

            for begin, finish in episodes:

                if (
                    merged
                    and begin - merged[-1][1]
                    <= merge_gap + 1e-9
                ):
                    previous_begin, previous_end = merged[-1]

                    merged[-1] = (
                        previous_begin,
                        max(previous_end, finish)
                    )

                else:
                    merged.append((begin, finish))

            count += sum(
                1 for begin, finish in merged
                if begin <= end and finish >= start
            )

        return count

    def process_mission(self):

        if self.completed:
            return

        raw_path = self.directory / 'raw_data.csv'
        result_path = self.directory / 'mission_result.json'

        # Le fichier JSON signale que la collecte est terminée.
        if not raw_path.exists() or not result_path.exists():
            return

        with result_path.open(encoding='utf-8') as file:
            result = json.load(file)

        with raw_path.open(encoding='utf-8') as file:
            rows = list(csv.DictReader(file))

        if not rows:
            self.get_logger().error('Aucune donnée exploitable.')
            self.completed = True
            return

        # Limiter les calculs à la durée effective de la mission.
        start = float(result['start_sim_time'])
        end = float(result['end_sim_time'])

        rows = [
            row for row in rows
            if start <= self.number(row, 'sim_time_s') <= end
        ]

        if not rows or end <= start:
            self.get_logger().error(
                'Intervalle expérimental invalide.'
            )
            self.completed = True
            return

        duration = end - start
        distance = self.traveled_distance(rows)

        cpu = self.average(
            self.valid_values(rows, 'cpu_percent')
        )

        ram = self.average(
            self.valid_values(rows, 'ram_mb')
        )

        human_distances = self.valid_values(
            rows, 'human_center_distance'
        )

        table_distances = self.valid_values(
            rows, 'table_center_distance'
        )

        # Distances entre centres : données complémentaires.
        min_human = (
            min(human_distances)
            if human_distances else math.nan
        )

        min_table = (
            min(table_distances)
            if table_distances else math.nan
        )

        wall_duration = float(
            result.get('wall_duration', math.nan)
        )

        rtf = (
            duration / wall_duration
            if wall_duration > 0 else math.nan
        )

        # Construction du bilan expérimental.
        msg = NavigationMetrics()

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.run_id = self.run_id
        msg.navigation_level = self.level
        msg.scenario = self.scenario
        msg.repetition = self.repetition

        reached = result.get('waypoints_reached')

        msg.success = (
            result['status'] == 'SUCCEEDED'
            and reached == 4
        )

        # Le message ROS utilise un entier non signé.
        # La valeur inconnue reste conservée dans le CSV.
        msg.waypoints_reached = (
            int(reached) if reached is not None else 0
        )
        msg.mission_duration = duration
        msg.distance_traveled = distance

        # Mesures indisponibles avant intégration des contacts
        # et du calcul géométrique des distances de sécurité.
        msg.collision_count = self.count_collisions(
            start, end
        )

        clearance_values = []

        with (self.directory / 'raw_data.csv').open(
            newline='', encoding='utf-8'
        ) as file:

            for row in csv.DictReader(file):

                stamp = self.number(row, 'sim_time_s')

                if start <= stamp <= end:

                    value = self.number(
                        row, 'min_obstacle_distance_m'
                    )

                    if math.isfinite(value):
                        clearance_values.append(value)

        msg.min_obstacle_distance = (
            min(clearance_values)
            if clearance_values else math.nan
        )

        msg.mean_cpu_percent = cpu
        msg.mean_ram_mb = ram
        msg.real_time_factor = rtf

        # Enregistrement du bilan individuel.
        summary = {
            'run_id': msg.run_id,
            'navigation_level': msg.navigation_level,
            'scenario': msg.scenario,
            'repetition': msg.repetition,
            'success': msg.success,
            'mission_status': result['status'],
            'waypoints_reached': reached,
            'valid_scenario': result.get('valid_scenario', False),
            'mission_duration_s': msg.mission_duration,
            'distance_traveled_m': msg.distance_traveled,
            'collision_count': msg.collision_count,
            'min_obstacle_distance_m': msg.min_obstacle_distance,
            'mean_cpu_percent': msg.mean_cpu_percent,
            'mean_ram_mb': msg.mean_ram_mb,
            'real_time_factor': msg.real_time_factor,
            'min_human_center_distance_m': min_human,
            'min_table_center_distance_m': min_table,
            'samples': len(rows)
        }

        output = self.directory / 'mission_metrics.csv'

        with output.open(
            'x', newline='', encoding='utf-8'
        ) as file:

            writer = csv.DictWriter(
                file, fieldnames=list(summary.keys())
            )

            writer.writeheader()
            writer.writerow(summary)

        self.publisher.publish(msg)
        self.completed = True

        self.get_logger().info(
            f'Indicateurs enregistrés : {output}'
        )

        self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = MetricsNode()

    try:
        while rclpy.ok() and not node.completed:
            rclpy.spin_once(node, timeout_sec=0.2)

        if not (node.directory / 'mission_metrics.csv').exists():
            raise RuntimeError(
                'Evaluation terminee sans indicateurs valides.'
            )

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
