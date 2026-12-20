#!/usr/bin/env python3

"""Gestionnaire de comportement sémantique pour ROS 2."""

import math

import rclpy

from rclpy.node import Node
from std_msgs.msg import String, Float32

from mobile_robot_interfaces.msg import DetectedObjectArray


class BehaviorManagerNode(Node):
    """Détermine le comportement selon les obstacles détectés."""

    def __init__(self):
        super().__init__("behavior_manager_node")

        # Paramètres des règles comportementales.
        self.declare_parameter("slowdown_distance", 2.0)
        self.declare_parameter("stop_distance", 1.0)
        self.declare_parameter("slowdown_factor", 0.4)
        self.declare_parameter("observation_timeout", 1.0)

        self.slowdown_distance = float(
            self.get_parameter("slowdown_distance").value
        )

        self.stop_distance = float(
            self.get_parameter("stop_distance").value
        )

        self.slowdown_factor = float(
            self.get_parameter("slowdown_factor").value
        )

        self.observation_timeout = float(
            self.get_parameter("observation_timeout").value
        )

        if not 0 < self.stop_distance < self.slowdown_distance:
            raise ValueError("Seuils de distance invalides")

        if not 0 <= self.slowdown_factor <= 1:
            raise ValueError("Facteur de ralentissement invalide")

        if self.observation_timeout <= 0:
            raise ValueError("Timeout invalide")

        # Classes nécessitant une adaptation comportementale.
        self.sensitive_classes = {"person"}

        # Etat initial : aucune observation récente.
        self.current_state = "UNKNOWN"
        self.current_factor = 0.0
        self.last_observation_time = None

        # Réception des objets suivis.
        self.subscription = self.create_subscription(
            DetectedObjectArray,
            "/semantic/tracked_objects",
            self.detection_callback,
            10,
        )

        # Publication de l'état comportemental.
        self.state_publisher = self.create_publisher(
            String,
            "/semantic/behavior_state",
            10,
        )

        # Publication du facteur de vitesse.
        self.factor_publisher = self.create_publisher(
            Float32,
            "/semantic/speed_factor",
            10,
        )

        # Publication périodique et surveillance des observations.
        self.timer = self.create_timer(
            0.2,
            self.timer_callback,
        )

        self.get_logger().info(
            "Gestionnaire sémantique prêt : "
            f"STOP <= {self.stop_distance:.2f} m ; "
            f"SLOWDOWN <= {self.slowdown_distance:.2f} m"
        )

    def publish_behavior(self, state, factor):
        """Publie l'état et le facteur de vitesse."""

        state_msg = String()
        state_msg.data = state

        factor_msg = Float32()
        factor_msg.data = float(factor)

        self.state_publisher.publish(state_msg)
        self.factor_publisher.publish(factor_msg)

        if state != self.current_state:
            self.get_logger().info(
                f"Comportement : {state} "
                f"(facteur={factor:.2f})"
            )

        self.current_state = state
        self.current_factor = factor

    def detection_callback(self, msg):
        """Analyse les objets suivis et choisit un comportement."""

        self.last_observation_time = (
            self.get_clock().now().nanoseconds * 1e-9
        )

        state = "NORMAL"
        factor = 1.0

        # On conserve le comportement le plus restrictif.
        for obj in msg.objects:

            if obj.class_name not in self.sensitive_classes:
                continue

            distance = float(obj.distance)

            if not math.isfinite(distance):
                continue

            if distance <= self.stop_distance:
                state = "STOP"
                factor = 0.0
                break

            if distance <= self.slowdown_distance:
                state = "SLOWDOWN"
                factor = min(
                    factor,
                    self.slowdown_factor,
                )

        self.publish_behavior(state, factor)

    def timer_callback(self):
        """Publie régulièrement l'état et surveille les pertes de données."""

        now = self.get_clock().now().nanoseconds * 1e-9

        if self.last_observation_time is None:
            self.publish_behavior("UNKNOWN", 0.0)
            return

        if now - self.last_observation_time > self.observation_timeout:
            self.publish_behavior("UNKNOWN", 0.0)
            return

        self.publish_behavior(
            self.current_state,
            self.current_factor,
        )


def main(args=None):
    """Point d'entrée ROS 2."""

    rclpy.init(args=args)
    node = None

    try:
        node = BehaviorManagerNode()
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
