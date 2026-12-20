#!/usr/bin/env python3

"""Détection sémantique YOLOv8 pour le robot mobile ROS 2."""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO

from mobile_robot_interfaces.msg import DetectedObject, DetectedObjectArray


class YoloDetectorNode(Node):
    """Détecte les objets dans les images RGB du robot."""

    def __init__(self):
        super().__init__("yolo_detector_node")

        # Paramètres de détection.
        self.declare_parameter("model_path", "yolov8n.pt")
        self.declare_parameter("confidence", 0.40)
        self.declare_parameter("image_size", 320)
        self.declare_parameter("max_frequency", 2.0)

        model_path = self.get_parameter("model_path").value
        self.confidence = float(self.get_parameter("confidence").value)
        self.image_size = int(self.get_parameter("image_size").value)
        self.max_frequency = float(
            self.get_parameter("max_frequency").value
        )

        if self.max_frequency <= 0:
            raise ValueError("max_frequency doit être positif")

        # Chargement du modèle pré-entraîné sur CPU.
        self.get_logger().info(
            f"Chargement du modèle YOLOv8 : {model_path}"
        )

        self.model = YOLO(model_path)
        self.bridge = CvBridge()

        # Publication des objets détectés.
        self.publisher = self.create_publisher(
            DetectedObjectArray,
            "/semantic/detections",
            10
        )

        # Réception des images de la caméra RGB-D.
        self.subscription = self.create_subscription(
            Image,
            "/camera/rgbd/image_raw",
            self.image_callback,
            qos_profile_sensor_data
        )

        self.last_inference_time = -float("inf")

        self.get_logger().info(
            f"Détecteur YOLOv8 prêt : {self.max_frequency:.1f} Hz maximum"
        )

    def image_callback(self, msg):
        """Traite une image et publie les détections."""

        now = time.monotonic()

        if now - self.last_inference_time < 1.0 / self.max_frequency:
            return

        self.last_inference_time = now

        try:
            # Conversion ROS 2 vers OpenCV.
            image = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8"
            )

            # Inférence YOLOv8 sur CPU.
            results = self.model.predict(
                source=image,
                device="cpu",
                imgsz=self.image_size,
                conf=self.confidence,
                verbose=False
            )

            # Création du message de détection.
            detections = DetectedObjectArray()
            detections.header = msg.header
            detections.image_width = msg.width
            detections.image_height = msg.height

            result = results[0]

            for box in result.boxes:
                obj = DetectedObject()

                class_id = int(box.cls[0].item())

                obj.class_id = class_id
                obj.class_name = str(result.names[class_id])
                obj.confidence = float(box.conf[0].item())

                coordinates = box.xyxy[0].tolist()

                obj.xmin = float(coordinates[0])
                obj.ymin = float(coordinates[1])
                obj.xmax = float(coordinates[2])
                obj.ymax = float(coordinates[3])

                # Distance calculée ultérieurement par fusion RGB-D.
                obj.distance = math.nan

                # Identifiant attribué ultérieurement par le suivi.
                obj.track_id = -1

                detections.objects.append(obj)

            self.publisher.publish(detections)

            if detections.objects:
                classes = [
                    obj.class_name for obj in detections.objects
                ]

                self.get_logger().info(
                    f"{len(classes)} objet(s) détecté(s) : "
                    + ", ".join(classes)
                )

        except Exception as exc:
            self.get_logger().error(
                f"Erreur pendant l'inférence : {exc}"
            )


def main(args=None):
    """Point d'entrée du nœud ROS 2."""

    rclpy.init(args=args)
    node = None

    try:
        node = YoloDetectorNode()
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
