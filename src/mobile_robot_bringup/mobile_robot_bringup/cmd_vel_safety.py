#!/usr/bin/env python3

"""Arbitrage et sécurisation des commandes de vitesse."""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool


class CmdVelSafety(Node):

    def __init__(self):
        super().__init__('cmd_vel_safety')

        self.timeout = 0.5
        self.positioning = False

        self.last_command = Twist()
        self.last_command_time = None

        self.publisher = self.create_publisher(
            Twist, '/cmd_vel_safe', 10
        )

        self.subscription = self.create_subscription(
            Twist, '/cmd_vel', self.command_callback, 10
        )

        self.p0_subscription = self.create_subscription(
            Twist, '/cmd_vel_p0', self.p0_callback, 10
        )

        self.mode_service = self.create_service(
            SetBool,
            '/cmd_vel_safety/set_positioning',
            self.set_positioning
        )

        self.timer = self.create_timer(0.05, self.update)

        self.get_logger().info(
            'Securite active : mode NAVIGATION, timeout 0.5 s'
        )

    def reset_command(self):
        self.last_command = Twist()
        self.last_command_time = None

    def set_positioning(self, request, response):

        self.positioning = bool(request.data)

        self.reset_command()
        self.publisher.publish(Twist())

        mode = (
            'POSITIONING'
            if self.positioning
            else 'NAVIGATION'
        )

        response.success = True
        response.message = mode

        self.get_logger().info(f'Mode actif : {mode}')

        return response

    def command_callback(self, msg):

        if self.positioning:
            return

        self.last_command = msg
        self.last_command_time = time.monotonic()

    def p0_callback(self, msg):

        if not self.positioning:
            return

        if not math.isfinite(msg.linear.x):
            self.reset_command()
            return

        command = Twist()

        command.linear.x = max(
            -0.10, min(0.10, msg.linear.x)
        )

        self.last_command = command
        self.last_command_time = time.monotonic()

    def update(self):

        command = Twist()

        if self.last_command_time is not None:

            elapsed = (
                time.monotonic() - self.last_command_time
            )

            if 0.0 <= elapsed <= self.timeout:
                command = self.last_command

        self.publisher.publish(command)


def main(args=None):

    rclpy.init(args=args)
    node = CmdVelSafety()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())

        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
