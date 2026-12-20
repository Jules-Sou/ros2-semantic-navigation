#!/usr/bin/env python3

"""Suivi temporel des objets détectés par YOLOv8."""

import math

import rclpy
from rclpy.node import Node

from mobile_robot_interfaces.msg import (
    DetectedObject,
    DetectedObjectArray,
)


class ObstacleTrackingNode(Node):
    """Associe les détections successives aux objets suivis."""

    def __init__(self):
        super().__init__("obstacle_tracking_node")

        # Paramètres du suivi.
        self.declare_parameter("max_pixel_distance", 100.0)
        self.declare_parameter("max_depth_difference", 1.0)
        self.declare_parameter("track_timeout", 2.0)

        self.max_pixel_distance = float(
            self.get_parameter("max_pixel_distance").value
        )

        self.max_depth_difference = float(
            self.get_parameter("max_depth_difference").value
        )

        self.track_timeout = float(
            self.get_parameter("track_timeout").value
        )

        if (
            self.max_pixel_distance <= 0
            or self.max_depth_difference <= 0
            or self.track_timeout <= 0
        ):
            raise ValueError("Les paramètres de suivi doivent être positifs")

        # Historique des objets suivis.
        self.tracks = {}
        self.next_track_id = 1

        # Réception des objets enrichis par la profondeur.
        self.subscription = self.create_subscription(
            DetectedObjectArray,
            "/semantic/fused_objects",
            self.detection_callback,
            10,
        )

        # Publication des objets avec identifiants persistants.
        self.publisher = self.create_publisher(
            DetectedObjectArray,
            "/semantic/tracked_objects",
            10,
        )

        self.get_logger().info("Suivi temporel des obstacles prêt.")

    @staticmethod
    def timestamp(stamp):
        """Convertit l'horodatage ROS en secondes."""

        return stamp.sec + stamp.nanosec * 1e-9

    @staticmethod
    def center(obj):
        """Calcule le centre d'une boîte englobante."""

        return (
            (obj.xmin + obj.xmax) / 2.0,
            (obj.ymin + obj.ymax) / 2.0,
        )

    def cleanup_tracks(self, current_time):
        """Supprime les pistes devenues trop anciennes."""

        expired = [
            track_id
            for track_id, track in self.tracks.items()
            if current_time - track["timestamp"] > self.track_timeout
        ]

        for track_id in expired:
            del self.tracks[track_id]

    def association_cost(self, obj, track):
        """Calcule le coût d'association entre objet et piste."""

        if obj.class_id != track["class_id"]:
            return math.inf

        cx, cy = self.center(obj)
        tx, ty = track["center"]

        pixel_distance = math.hypot(cx - tx, cy - ty)

        if pixel_distance > self.max_pixel_distance:
            return math.inf

        # Vérification de cohérence des profondeurs.
        if (
            math.isfinite(obj.distance)
            and math.isfinite(track["distance"])
        ):
            depth_difference = abs(
                obj.distance - track["distance"]
            )

            if depth_difference > self.max_depth_difference:
                return math.inf

        return pixel_distance

    def detection_callback(self, msg):
        """Associe les objets aux pistes existantes."""

        current_time = self.timestamp(msg.header.stamp)

        self.cleanup_tracks(current_time)

        # Création du message de sortie.
        output = DetectedObjectArray()
        output.header = msg.header
        output.image_width = msg.image_width
        output.image_height = msg.image_height

        # Construction des associations possibles.
        candidates = []

        for index, obj in enumerate(msg.objects):
            for track_id, track in self.tracks.items():
                cost = self.association_cost(obj, track)

                if math.isfinite(cost):
                    candidates.append(
                        (cost, index, track_id)
                    )

        # Association gloutonne : une piste par objet.
        candidates.sort(key=lambda item: item[0])

        assignments = {}
        used_tracks = set()

        for cost, index, track_id in candidates:
            if index in assignments:
                continue

            if track_id in used_tracks:
                continue

            assignments[index] = track_id
            used_tracks.add(track_id)

        # Mise à jour des pistes et des messages.
        for index, obj in enumerate(msg.objects):

            if index in assignments:
                track_id = assignments[index]
            else:
                track_id = self.next_track_id
                self.next_track_id += 1

            cx, cy = self.center(obj)

            self.tracks[track_id] = {
                "class_id": obj.class_id,
                "center": (cx, cy),
                "distance": float(obj.distance),
                "timestamp": current_time,
            }

            tracked = DetectedObject()

            tracked.class_id = obj.class_id
            tracked.class_name = obj.class_name
            tracked.confidence = obj.confidence

            tracked.xmin = obj.xmin
            tracked.ymin = obj.ymin
            tracked.xmax = obj.xmax
            tracked.ymax = obj.ymax

            tracked.distance = obj.distance
            tracked.track_id = track_id

            output.objects.append(tracked)

        self.publisher.publish(output)

        if output.objects:
            summary = [
                f"{obj.class_name}(ID={obj.track_id})"
                for obj in output.objects
            ]

            self.get_logger().info(
                "Suivi : " + ", ".join(summary)
            )


def main(args=None):
    """Point d'entrée ROS 2."""

    rclpy.init(args=args)
    node = None

    try:
        node = ObstacleTrackingNode()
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
