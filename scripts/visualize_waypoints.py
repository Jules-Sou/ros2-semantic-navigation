#!/usr/bin/env python3

"""Visualisation des waypoints expérimentaux dans RViz."""

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


class WaypointVisualizer(Node):

    def __init__(self):
        super().__init__('waypoint_visualizer')

        self.publisher = self.create_publisher(
            MarkerArray, '/experiment/waypoints', 10
        )

        self.points = [
            (2.0, 0.0),
            (3.1896, -0.3246),
            (2.6305, -1.6432),
            (-2.2865, -0.6907),
            (-4.8190, -2.1925)
        ]

        self.create_timer(1.0, self.publish_markers)

    def publish_markers(self):
        markers = MarkerArray()

        for i, (x, y) in enumerate(self.points):

            marker = Marker()
            marker.header.frame_id = 'map'
            marker.ns = 'waypoints'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = x
            marker.pose.position.y = y
            marker.pose.position.z = 0.15
            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.28
            marker.scale.y = 0.28
            marker.scale.z = 0.28

            marker.color.r = 0.0 if i == 0 else 1.0
            marker.color.g = 0.65 if i == 0 else 0.0
            marker.color.a = 1.0

            markers.markers.append(marker)

            label = Marker()
            label.header.frame_id = 'map'
            label.ns = 'waypoint_labels'
            label.id = i
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD

            label.pose.position.x = x
            label.pose.position.y = y
            label.pose.position.z = 0.65
            label.pose.orientation.w = 1.0

            label.scale.z = 0.50
            label.color.r = 0.0 if i == 0 else 1.0
            label.color.g = 0.65 if i == 0 else 0.0
            label.color.a = 1.0

            label.text = f'P{i}'

            markers.markers.append(label)

        self.publisher.publish(markers)


def main():
    rclpy.init()
    node = WaypointVisualizer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
