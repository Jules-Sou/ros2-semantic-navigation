#!/usr/bin/env python3

"""Diagnostic non intrusif des positions Gazebo pour les essais N3."""

import argparse
import math
import time

import rclpy
from rclpy.node import Node
from gazebo_msgs.msg import ModelStates


class PositionDiagnostic(Node):

    def __init__(self, duration):
        super().__init__("diagnostic_positions_n3")

        self.duration = duration
        self.start_time = time.monotonic()
        self.last_print = None
        self.initial_robot = None
        self.latest_robot = None
        self.samples = 0

        self.subscription = self.create_subscription(
            ModelStates,
            "/gazebo/model_states",
            self.callback,
            10
        )

    @staticmethod
    def yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    def callback(self, msg):
        if "mobile_robot" not in msg.name:
            return

        now = time.monotonic()

        robot_index = msg.name.index("mobile_robot")
        robot_pose = msg.pose[robot_index]
        robot_twist = msg.twist[robot_index]

        x = robot_pose.position.x
        y = robot_pose.position.y
        yaw = self.yaw_from_quaternion(robot_pose.orientation)

        speed = math.hypot(
            robot_twist.linear.x,
            robot_twist.linear.y
        )

        if self.initial_robot is None:
            self.initial_robot = (x, y, yaw)

        self.latest_robot = (x, y, yaw)

        # Afficher une mesure toutes les deux secondes.
        if self.last_print is not None and now - self.last_print < 2.0:
            return

        self.last_print = now
        self.samples += 1

        print(
            f"\n[{now - self.start_time:.1f} s] "
            f"ROBOT : x={x:.3f}, y={y:.3f}, "
            f"yaw={yaw:.3f}, v={speed:.4f} m/s"
        )

        positions = {}

        for name in ("human_actor_01", "human_collision_proxy"):
            if name in msg.name:
                index = msg.name.index(name)
                pose = msg.pose[index]

                positions[name] = (
                    pose.position.x,
                    pose.position.y,
                    pose.position.z
                )

                print(
                    f"  {name} : "
                    f"x={pose.position.x:.3f}, "
                    f"y={pose.position.y:.3f}, "
                    f"z={pose.position.z:.3f}"
                )

        if "human_actor_01" in positions:
            ax, ay, _ = positions["human_actor_01"]

            distance = math.hypot(x - ax, y - ay)

            print(
                f"  Distance robot-acteur : "
                f"{distance:.3f} m"
            )

        if (
            "human_actor_01" in positions
            and "human_collision_proxy" in positions
        ):
            ax, ay, _ = positions["human_actor_01"]
            px, py, _ = positions["human_collision_proxy"]

            error = math.hypot(ax - px, ay - py)

            print(
                f"  Écart acteur-proxy : "
                f"{error:.4f} m"
            )

    def print_summary(self):
        print("\n========== BILAN DIAGNOSTIC N3 ==========")

        if self.initial_robot is None or self.latest_robot is None:
            print("Aucune mesure reçue.")
            return

        x0, y0, yaw0 = self.initial_robot
        x1, y1, yaw1 = self.latest_robot

        displacement = math.hypot(x1 - x0, y1 - y0)
        yaw_change = math.atan2(
            math.sin(yaw1 - yaw0),
            math.cos(yaw1 - yaw0)
        )

        print(f"Mesures affichées : {self.samples}")
        print(f"Position initiale : ({x0:.3f}, {y0:.3f})")
        print(f"Position finale   : ({x1:.3f}, {y1:.3f})")
        print(f"Déplacement net   : {displacement:.4f} m")
        print(f"Variation yaw     : {yaw_change:.4f} rad")

        print(
            "\nRemarque : le déplacement net ne représente "
            "pas nécessairement la distance totale parcourue."
        )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--duration",
        type=float,
        default=20.0,
        help="Durée du diagnostic en secondes (défaut : 20)"
    )
    args = parser.parse_args()

    if args.duration <= 0:
        parser.error("--duration doit être strictement positif")

    rclpy.init()
    node = PositionDiagnostic(args.duration)

    try:
        print("========== SURVEILLANCE GAZEBO N3 ==========")
        print(f"Durée : {args.duration:.1f} secondes")

        while time.monotonic() - node.start_time < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)

        node.print_summary()

    except KeyboardInterrupt:
        print("\nDiagnostic interrompu.")
        node.print_summary()

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
