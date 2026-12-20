#!/usr/bin/env python3

"""Diagnostic des objets fusionnés et suivis par la perception N3."""

import time
import rclpy

from rclpy.node import Node
from mobile_robot_interfaces.msg import DetectedObjectArray


class PerceptionDiagnostic(Node):

    def __init__(self):
        super().__init__("diagnostic_perception_n3")

        self.fused_messages = 0
        self.tracked_messages = 0
        self.valid_distances = 0
        self.track_ids = set()

        self.create_subscription(
            DetectedObjectArray,
            "/semantic/fused_objects",
            self.fused_callback,
            10
        )

        self.create_subscription(
            DetectedObjectArray,
            "/semantic/tracked_objects",
            self.tracked_callback,
            10
        )

    def fused_callback(self, msg):
        self.fused_messages += 1

        for obj in msg.objects:
            if obj.class_name != "person":
                continue

            if obj.distance > 0:
                self.valid_distances += 1

            print(
                f"[FUSION] person | "
                f"distance={obj.distance:.3f} m | "
                f"confiance={obj.confidence:.3f}"
            )

    def tracked_callback(self, msg):
        self.tracked_messages += 1

        for obj in msg.objects:
            if obj.class_name != "person":
                continue

            self.track_ids.add(obj.track_id)

            print(
                f"[TRACKING] person | "
                f"ID={obj.track_id} | "
                f"distance={obj.distance:.3f} m"
            )


def main():
    rclpy.init()
    node = PerceptionDiagnostic()

    try:
        print("========== DIAGNOSTIC PERCEPTION N3 ==========")
        print("Durée : 30 secondes")

        start = time.monotonic()

        while time.monotonic() - start < 30:
            rclpy.spin_once(node, timeout_sec=0.2)

        print("\n========== BILAN ==========")
        print(f"Messages fusion : {node.fused_messages}")
        print(f"Messages tracking : {node.tracked_messages}")
        print(f"Distances positives : {node.valid_distances}")
        print(f"Identifiants observés : {sorted(node.track_ids)}")

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
