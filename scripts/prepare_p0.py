#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ModelStates


class PrepareP0(Node):

    def __init__(self):
        super().__init__('prepare_p0')

        self.target_x = 2.0
        self.target_y = 0.0
        self.target_yaw = -math.pi / 2

        self.position_tolerance = 0.01
        self.yaw_tolerance = 0.05
        self.speed_tolerance = 0.01

        self.max_speed = 0.10
        self.timeout = 60.0

        self.pose = None
        self.speed = None
        self.last_update = None

        self.publisher = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.subscription = self.create_subscription(
            ModelStates,
            '/gazebo/model_states',
            self.state_callback,
            10
        )

    def state_callback(self, msg):
        if 'mobile_robot' not in msg.name:
            return

        i = msg.name.index('mobile_robot')

        p = msg.pose[i].position
        q = msg.pose[i].orientation
        v = msg.twist[i].linear

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        self.pose = (p.x, p.y, yaw)
        self.speed = math.hypot(v.x, v.y)
        self.last_update = time.monotonic()

    def stop(self):
        self.publisher.publish(Twist())

    def show_pose(self, title):
        x, y, yaw = self.pose

        print(f"\n========== {title} ==========")
        print(f"X       : {x:.4f} m")
        print(f"Y       : {y:.4f} m")
        print(f"Yaw     : {yaw:.4f} rad")
        print(f"Vitesse : {self.speed:.4f} m/s")
        print(
            f"Erreur  : "
            f"{math.hypot(x-self.target_x, y-self.target_y):.4f} m"
        )

    def run(self):
        deadline = time.monotonic() + self.timeout

        while self.pose is None:
            if time.monotonic() >= deadline:
                print("ERREUR : etat Gazebo indisponible.")
                return False

            rclpy.spin_once(self, timeout_sec=0.1)

        if self.count_publishers('/cmd_vel') > 1:
            print("ERREUR : autre editeur actif sur /cmd_vel.")
            return False

        self.show_pose("POSITION INITIALE")

        while rclpy.ok() and time.monotonic() < deadline:

            rclpy.spin_once(self, timeout_sec=0.02)

            if time.monotonic() - self.last_update > 0.5:
                print("ERREUR : donnees Gazebo perimees.")
                return False

            if self.count_publishers('/cmd_vel') > 1:
                print("ERREUR : conflit de commandes.")
                return False

            x, y, yaw = self.pose

            dx = self.target_x - x
            dy = self.target_y - y

            error = math.hypot(dx, dy)

            yaw_error = math.atan2(
                math.sin(self.target_yaw - yaw),
                math.cos(self.target_yaw - yaw)
            )

            if abs(yaw_error) > self.yaw_tolerance:
                print("ERREUR : orientation hors tolerance.")
                return False

            lateral_error = (
                -dx * math.sin(yaw)
                + dy * math.cos(yaw)
            )

            if abs(lateral_error) > self.position_tolerance:
                print("ERREUR : ecart lateral trop important.")
                return False

            if error <= self.position_tolerance:
                self.stop()

                end = time.monotonic() + 0.5

                while time.monotonic() < end:
                    self.stop()
                    rclpy.spin_once(self, timeout_sec=0.05)

                self.show_pose("POSITION FINALE")

                x, y, yaw = self.pose

                final_error = math.hypot(
                    x - self.target_x,
                    y - self.target_y
                )

                if final_error <= 0.02 and \
                        self.speed <= self.speed_tolerance:

                    print("\nP0_PREPARED")
                    return True

                continue

            longitudinal_error = (
                dx * math.cos(yaw)
                + dy * math.sin(yaw)
            )

            command = Twist()

            command.linear.x = max(
                -self.max_speed,
                min(self.max_speed, 1.5 * longitudinal_error)
            )

            self.publisher.publish(command)

            time.sleep(0.03)

        print("ERREUR : delai de positionnement depasse.")
        return False


def main():
    rclpy.init()
    node = PrepareP0()
    success = False

    try:
        success = node.run()

    except KeyboardInterrupt:
        print("\nPositionnement interrompu.")

    finally:
        if rclpy.ok():
            for _ in range(10):
                node.stop()
                time.sleep(0.05)

        node.destroy_node()
        rclpy.try_shutdown()

    raise SystemExit(0 if success else 1)


if __name__ == '__main__':
    main()
