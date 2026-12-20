#!/usr/bin/env python3

"""Fusion des détections YOLOv8 avec la profondeur RGB-D."""

import math

import numpy as np
import rclpy

from collections import deque
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from mobile_robot_interfaces.msg import DetectedObjectArray


class SemanticFusionNode(Node):
    """Associe les objets détectés aux mesures de profondeur."""

    def __init__(self):
        super().__init__("semantic_fusion_node")

        # Paramètres de synchronisation et de profondeur.
        self.declare_parameter("max_time_difference", 0.15)
        self.declare_parameter("min_depth", 0.2)
        self.declare_parameter("max_depth", 5.0)
        self.declare_parameter("roi_scale", 0.5)
        self.declare_parameter("depth_buffer_size", 30)

        self.max_dt = float(
            self.get_parameter("max_time_difference").value
        )
        self.min_depth = float(
            self.get_parameter("min_depth").value
        )
        self.max_depth = float(
            self.get_parameter("max_depth").value
        )
        self.roi_scale = float(
            self.get_parameter("roi_scale").value
        )
        buffer_size = int(
            self.get_parameter("depth_buffer_size").value
        )

        if self.max_dt < 0:
            raise ValueError("max_time_difference doit être >= 0")

        if not 0 < self.min_depth < self.max_depth:
            raise ValueError("Intervalle de profondeur invalide")

        if not 0 < self.roi_scale <= 1:
            raise ValueError("roi_scale doit appartenir à ]0, 1]")

        if buffer_size < 1:
            raise ValueError("depth_buffer_size doit être >= 1")

        # Conservation temporaire des images de profondeur.
        self.bridge = CvBridge()
        self.depth_buffer = deque(maxlen=buffer_size)

        # Réception des images de profondeur.
        self.depth_sub = self.create_subscription(
            Image,
            "/camera/rgbd/depth/image_raw",
            self.depth_callback,
            qos_profile_sensor_data,
        )

        # Réception des objets détectés par YOLOv8.
        self.detection_sub = self.create_subscription(
            DetectedObjectArray,
            "/semantic/detections",
            self.detection_callback,
            10,
        )

        # Publication des objets enrichis par la profondeur.
        self.publisher = self.create_publisher(
            DetectedObjectArray,
            "/semantic/fused_objects",
            10,
        )

        self.get_logger().info(
            "Fusion RGB-D prête : "
            f"tolérance={self.max_dt:.3f}s"
        )

    @staticmethod
    def stamp_to_seconds(stamp):
        """Convertit un horodatage ROS en secondes."""

        return stamp.sec + stamp.nanosec * 1e-9

    def depth_callback(self, msg):
        """Conserve une image de profondeur et son horodatage."""

        try:
            depth = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="passthrough",
            )

            depth = np.asarray(depth)

            # Gazebo peut fournir une profondeur en mètres ou mm.
            if msg.encoding == "16UC1":
                depth = depth.astype(np.float32) / 1000.0
            elif msg.encoding == "32FC1":
                depth = depth.astype(np.float32)
            else:
                self.get_logger().warning(
                    f"Encodage profondeur non pris en charge : "
                    f"{msg.encoding}"
                )
                return

            stamp = self.stamp_to_seconds(msg.header.stamp)

            self.depth_buffer.append((stamp, depth))

        except Exception as exc:
            self.get_logger().error(
                f"Erreur profondeur : {exc}"
            )

    def find_depth(self, target_stamp):
        """Recherche la profondeur la plus proche temporellement."""

        if not self.depth_buffer:
            return None

        closest = min(
            self.depth_buffer,
            key=lambda item: abs(item[0] - target_stamp),
        )

        if abs(closest[0] - target_stamp) > self.max_dt:
            return None

        return closest[1]

    def estimate_distance(self, depth, obj, image_width, image_height):
        """Estime la distance médiane dans la boîte englobante."""

        height, width = depth.shape[:2]

        if image_width <= 0 or image_height <= 0:
            return math.nan

        # Conversion des coordonnées RGB vers la grille profondeur.
        sx = width / image_width
        sy = height / image_height

        xmin = obj.xmin * sx
        xmax = obj.xmax * sx
        ymin = obj.ymin * sy
        ymax = obj.ymax * sy

        if xmax <= xmin or ymax <= ymin:
            return math.nan

        # Réduction de la zone pour limiter les pixels d'arrière-plan.
        cx = (xmin + xmax) / 2.0
        cy = (ymin + ymax) / 2.0

        half_w = (xmax - xmin) * self.roi_scale / 2.0
        half_h = (ymax - ymin) * self.roi_scale / 2.0

        x1 = max(0, int(math.floor(cx - half_w)))
        x2 = min(width, int(math.ceil(cx + half_w)))
        y1 = max(0, int(math.floor(cy - half_h)))
        y2 = min(height, int(math.ceil(cy + half_h)))

        if x2 <= x1 or y2 <= y1:
            return math.nan

        roi = depth[y1:y2, x1:x2]

        # Exclusion des valeurs invalides ou hors portée.
        valid = roi[
            np.isfinite(roi)
            & (roi >= self.min_depth)
            & (roi <= self.max_depth)
        ]

        if valid.size == 0:
            return math.nan

        return float(np.median(valid))

    def detection_callback(self, msg):
        """Enrichit les détections avec leur distance."""

        stamp = self.stamp_to_seconds(msg.header.stamp)
        depth = self.find_depth(stamp)

        # Création d'un nouveau message sans modifier l'original.
        fused = DetectedObjectArray()
        fused.header = msg.header
        fused.image_width = msg.image_width
        fused.image_height = msg.image_height

        matched = 0

        for obj in msg.objects:
            new_obj = type(obj)()
            new_obj.class_id = obj.class_id
            new_obj.class_name = obj.class_name
            new_obj.confidence = obj.confidence

            new_obj.xmin = obj.xmin
            new_obj.ymin = obj.ymin
            new_obj.xmax = obj.xmax
            new_obj.ymax = obj.ymax

            new_obj.track_id = obj.track_id
            new_obj.distance = math.nan

            if depth is not None:
                new_obj.distance = self.estimate_distance(
                    depth,
                    obj,
                    msg.image_width,
                    msg.image_height,
                )

                if math.isfinite(new_obj.distance):
                    matched += 1

            fused.objects.append(new_obj)

        self.publisher.publish(fused)

        if fused.objects:
            self.get_logger().info(
                f"Fusion : {matched}/{len(fused.objects)} "
                "objet(s) avec distance valide"
            )


def main(args=None):
    """Point d'entrée ROS 2."""

    rclpy.init(args=args)
    node = None

    try:
        node = SemanticFusionNode()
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
