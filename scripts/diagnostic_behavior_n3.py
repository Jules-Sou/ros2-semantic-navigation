#!/usr/bin/env python3

"""Diagnostic synchronisé du comportement sémantique N3."""

import argparse
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32
from mobile_robot_interfaces.msg import DetectedObjectArray


class BehaviorDiagnostic(Node):

    def __init__(self):
        super().__init__("diagnostic_behavior_n3")

        self.state = None
        self.factor = None
        self.distance = None

        self.observed_states = set()
        self.observed_factors = set()

        self.create_subscription(
            String,
            "/semantic/behavior_state",
            self.state_callback,
            10
        )

        self.create_subscription(
            Float32,
            "/semantic/speed_factor",
            self.factor_callback,
            10
        )

        self.create_subscription(
            DetectedObjectArray,
            "/semantic/tracked_objects",
            self.tracking_callback,
            10
        )

    def state_callback(self, msg):
        if msg.data != self.state:
            self.state = msg.data
            self.observed_states.add(msg.data)
            self.report("TRANSITION")

    def factor_callback(self, msg):
        value = round(float(msg.data), 2)

        if value != self.factor:
            self.factor = value
            self.observed_factors.add(value)
            self.report("FACTEUR")

    def tracking_callback(self, msg):
        distances = [
            float(obj.distance)
            for obj in msg.objects
            if obj.class_name == "person"
            and obj.distance > 0
        ]

        self.distance = min(distances) if distances else None

    def report(self, event):
        distance = (
            f"{self.distance:.3f} m"
            if self.distance is not None
            else "non disponible"
        )

        print(
            f"[{event}] "
            f"état={self.state} | "
            f"facteur={self.factor} | "
            f"distance_personne={distance}",
            flush=True
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--duration",
        type=float,
        default=40.0
    )
    args = parser.parse_args()

    if args.duration <= 0:
        parser.error("La durée doit être positive.")

    rclpy.init()
    node = BehaviorDiagnostic()

    try:
        print("========== DIAGNOSTIC COMPORTEMENT N3 ==========")
        print(f"Durée : {args.duration:.1f} secondes")

        start = time.monotonic()

        while time.monotonic() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)

        print("\n========== BILAN ==========")
        print(f"États observés : {sorted(node.observed_states)}")
        print(f"Facteurs observés : {sorted(node.observed_factors)}")

    except KeyboardInterrupt:
        print("\nDiagnostic interrompu.")

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
