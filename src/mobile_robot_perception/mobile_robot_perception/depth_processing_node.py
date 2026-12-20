# Filtrage léger du nuage RGB-D pour la navigation N2.

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import PointCloud2


class DepthProcessingNode(Node):

    def __init__(self):
        super().__init__('depth_processing_node')

        # Paramètres du filtre.
        self.declare_parameter('input_topic', '/camera/rgbd/points')
        self.declare_parameter('output_topic', '/camera/filtered_points')
        self.declare_parameter('sampling_step', 4)
        self.declare_parameter('max_frequency', 5.0)

        input_topic = self.get_parameter(
            'input_topic'
        ).value

        output_topic = self.get_parameter(
            'output_topic'
        ).value

        self.step = int(
            self.get_parameter('sampling_step').value
        )

        frequency = float(
            self.get_parameter('max_frequency').value
        )

        if self.step < 1 or frequency <= 0:
            raise ValueError('Paramètres de filtrage invalides')

        self.min_period = 1.0 / frequency
        self.last_time = None

        # Abonnement au nuage de points original.
        self.subscription = self.create_subscription(
            PointCloud2,
            input_topic,
            self.pointcloud_callback,
            qos_profile_sensor_data
        )

        # Publication du nuage filtré.
        self.publisher = self.create_publisher(
            PointCloud2,
            output_topic,
            qos_profile_sensor_data
        )

        self.get_logger().info(
            f'Filtre RGB-D actif : {input_topic} -> {output_topic}, '
            f'pas={self.step}, fréquence max={frequency} Hz'
        )

    def pointcloud_callback(self, msg):

        # Limitation de la fréquence de traitement.
        stamp = msg.header.stamp.sec + (
            msg.header.stamp.nanosec * 1e-9
        )

        if self.last_time is not None:
            elapsed = stamp - self.last_time

            if 0 <= elapsed < self.min_period:
                return

        # Accepter un éventuel redémarrage du temps simulé.
        self.last_time = stamp

        if msg.height <= 1 or msg.width == 0:
            self.get_logger().warning(
                'Nuage non organisé : filtrage ignoré'
            )
            return

        if msg.row_step < msg.width * msg.point_step:
            self.get_logger().warning(
                'Structure PointCloud2 invalide'
            )
            return

        # Vue NumPy sur les octets du nuage organisé.
        raw = np.frombuffer(msg.data, dtype=np.uint8)

        expected = msg.height * msg.row_step

        if raw.size < expected:
            self.get_logger().warning(
                'Taille des données PointCloud2 insuffisante'
            )
            return

        rows = raw[:expected].reshape(
            msg.height,
            msg.row_step
        )

        # Conserver un pixel sur N dans chaque direction.
        selected_rows = rows[::self.step]

        point_bytes = np.ascontiguousarray(
            selected_rows.reshape(
                -1,
                msg.row_step
            )
        )

        points = np.ndarray(
            shape=(
                selected_rows.shape[0],
                msg.width,
                msg.point_step
            ),
            dtype=np.uint8,
            buffer=point_bytes,
            strides=(
                msg.row_step,
                msg.point_step,
                1
            )
        )

        sampled = np.ascontiguousarray(
            points[:, ::self.step, :]
        )

        # Construire le message de sortie.
        output = PointCloud2()

        output.header = msg.header
        output.height = sampled.shape[0]
        output.width = sampled.shape[1]

        output.fields = msg.fields
        output.is_bigendian = msg.is_bigendian
        output.point_step = msg.point_step

        output.row_step = (
            output.width * output.point_step
        )

        output.data = sampled.tobytes()
        output.is_dense = msg.is_dense

        self.publisher.publish(output)


def main(args=None):

    rclpy.init(args=args)

    node = DepthProcessingNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
