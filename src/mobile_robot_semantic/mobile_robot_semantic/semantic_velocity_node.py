#!/usr/bin/env python3

"""Adaptation sémantique des commandes de vitesse ROS 2."""

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import Float32


class SemanticVelocityNode(Node):
    """Applique un facteur sémantique aux commandes Nav2."""

    def __init__(self):
        super().__init__("semantic_velocity_node")

        # Paramètres de fonctionnement.
        self.declare_parameter("command_timeout", 0.5)
        self.declare_parameter("semantic_timeout", 1.0)
        self.declare_parameter("publish_frequency", 20.0)

        self.command_timeout = float(
            self.get_parameter("command_timeout").value
        )

        self.semantic_timeout = float(
            self.get_parameter("semantic_timeout").value
        )

        frequency = float(
            self.get_parameter("publish_frequency").value
        )

        if self.command_timeout <= 0:
            raise ValueError("command_timeout invalide")

        if self.semantic_timeout <= 0:
            raise ValueError("semantic_timeout invalide")

        if frequency <= 0:
            raise ValueError("publish_frequency invalide")

        # État initial conservateur.
        self.last_command = Twist()
        self.last_command_time = None

        self.speed_factor = 0.0
        self.last_factor_time = None

        self.last_status = None

        # Commandes provenant de Nav2.
        self.command_subscription = self.create_subscription(
            Twist,
            "/cmd_vel_smoothed_n3",
            self.command_callback,
            10,
        )

        # Facteur provenant du gestionnaire sémantique.
        self.factor_subscription = self.create_subscription(
            Float32,
            "/semantic/speed_factor",
            self.factor_callback,
            10,
        )

        # Commandes transmises au contrôleur de sécurité.
        self.publisher = self.create_publisher(
            Twist,
            "/cmd_vel",
            10,
        )

        self.timer = self.create_timer(
            1.0 / frequency,
            self.update,
        )

        self.get_logger().info(
            "Contrôleur sémantique actif : "
            f"fréquence={frequency:.1f} Hz"
        )

    def now_seconds(self):
        """Retourne le temps ROS en secondes."""

        return self.get_clock().now().nanoseconds * 1e-9

    def command_callback(self, msg):
        """Mémorise la dernière commande Nav2."""

        self.last_command = msg
        self.last_command_time = self.now_seconds()

    def factor_callback(self, msg):
        """Mémorise le facteur sémantique."""

        factor = float(msg.data)

        if not math.isfinite(factor):
            self.speed_factor = 0.0
        else:
            self.speed_factor = max(
                0.0,
                min(1.0, factor),
            )

        self.last_factor_time = self.now_seconds()

    def is_recent(self, timestamp, timeout):
        """Vérifie la fraîcheur d'une information."""

        if timestamp is None:
            return False

        elapsed = self.now_seconds() - timestamp

        return 0.0 <= elapsed <= timeout

    def update(self):
        """Publie une commande adaptée ou un arrêt."""

        command = Twist()

        command_valid = self.is_recent(
            self.last_command_time,
            self.command_timeout,
        )

        factor_valid = self.is_recent(
            self.last_factor_time,
            self.semantic_timeout,
        )

        if not command_valid:
            status = "NO_NAV_COMMAND"

        elif not factor_valid:
            status = "NO_SEMANTIC_DATA"

        else:
            status = "ACTIVE"

            factor = self.speed_factor

            command.linear.x = (
                self.last_command.linear.x * factor
            )

            command.linear.y = (
                self.last_command.linear.y * factor
            )

            command.linear.z = (
                self.last_command.linear.z * factor
            )

            command.angular.x = (
                self.last_command.angular.x * factor
            )

            command.angular.y = (
                self.last_command.angular.y * factor
            )

            command.angular.z = (
                self.last_command.angular.z * factor
            )

        self.publisher.publish(command)

        if status != self.last_status:
            self.get_logger().info(
                f"État du contrôleur : {status}"
            )

        self.last_status = status


def main(args=None):
    """Point d'entrée ROS 2."""

    rclpy.init(args=args)
    node = None

    try:
        node = SemanticVelocityNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if node is not None:
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
