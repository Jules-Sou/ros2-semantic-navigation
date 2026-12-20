"""Detection et enregistrement des episodes de collision."""

import csv
import json
import math

from gazebo_msgs.msg import ContactsState
from rclpy.qos import qos_profile_sensor_data


class CollisionMonitor:

    COMPONENTS = (
        'base_link',
        'camera',
        'front_caster',
        'lidar',
        'left_wheel',
        'right_wheel'
    )

    def __init__(self, node, directory):

        self.node = node
        self.directory = directory

        # Contacts actifs pour chaque capteur.
        self.active_contacts = {
            component: set()
            for component in self.COMPONENTS
        }

        self.received = {
            component: 0
            for component in self.COMPONENTS
        }

        self.last_stamp = {}
        self.first_stamp = {}
        self.max_gap = {
            component: 0.0
            for component in self.COMPONENTS
        }
        self.active_obstacles = set()
        self.collision_count = 0

        self.file = (
            directory / 'collision_events.csv'
        ).open('x', newline='', encoding='utf-8')

        self.writer = csv.writer(self.file)

        self.writer.writerow([
            'sim_time_s',
            'event',
            'obstacle',
            'sensor'
        ])

        self.subscriptions = []

        for component in self.COMPONENTS:

            subscription = node.create_subscription(
                ContactsState,
                f'/evaluation/contacts/{component}',
                lambda msg, c=component: self.callback(msg, c),
                qos_profile_sensor_data
            )

            self.subscriptions.append(subscription)

        self.node.get_logger().info(
            'Surveillance des six capteurs de contacts initialisee.'
        )

    @staticmethod
    def model_name(collision_name):

        return collision_name.split('::')[0]

    def extract_obstacles(self, msg):

        obstacles = set()

        for contact in msg.states:

            model1 = self.model_name(
                contact.collision1_name
            )

            model2 = self.model_name(
                contact.collision2_name
            )

            if model1 == 'mobile_robot':
                obstacle = model2

            elif model2 == 'mobile_robot':
                obstacle = model1

            else:
                continue

            # Exclure le sol et les contacts internes.
            if obstacle in (
                '',
                'ground_plane',
                'mobile_robot'
            ):
                continue

            obstacles.add(obstacle)

        return obstacles

    def callback(self, msg, component):

        stamp = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec * 1e-9
        )

        if stamp <= 0.0:
            stamp = self.node.sim_time

        if not math.isfinite(stamp):
            return

        previous = self.last_stamp.get(
            component, -math.inf
        )

        if stamp < previous:
            return

        if component not in self.first_stamp:
            self.first_stamp[component] = stamp

        if math.isfinite(previous):
            self.max_gap[component] = max(
                self.max_gap[component],
                stamp - previous
            )

        self.last_stamp[component] = stamp
        self.received[component] += 1

        self.active_contacts[component] = (
            self.extract_obstacles(msg)
        )

        self.update_episodes(stamp, component)

    def update_episodes(self, stamp, component):

        current = set()

        for contacts in self.active_contacts.values():
            current.update(contacts)

        started = current - self.active_obstacles
        ended = self.active_obstacles - current

        for obstacle in sorted(started):

            self.collision_count += 1

            self.writer.writerow([
                stamp,
                'START',
                obstacle,
                component
            ])

            self.node.get_logger().warning(
                f'Collision detectee : {obstacle}'
            )

        for obstacle in sorted(ended):

            self.writer.writerow([
                stamp,
                'END',
                obstacle,
                component
            ])

        self.active_obstacles = current

        if started or ended:
            self.file.flush()

    def close(self):

        status = {
            'messages_received': self.received,
            'first_stamp': self.first_stamp,
            'last_stamp': self.last_stamp,
            'max_gap_s': self.max_gap,
            'all_sensors_received': all(
                count > 0 for count in self.received.values()
            ),
            'total_observed_episodes': self.collision_count
        }

        with (self.directory / 'collision_status.json').open(
            'w', encoding='utf-8'
        ) as file:
            json.dump(status, file, indent=4)

        self.file.flush()
        self.file.close()

        print(
            f'Episodes de collision observes : '
            f'{self.collision_count}'
        )

        for component, count in self.received.items():

            print(
                f'Contacts {component} : '
                f'{count} messages recus'
            )
