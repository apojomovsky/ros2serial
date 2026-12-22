#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Alexis Pojomovsky and ros2serial contributors

"""Answer the tutorial board: light its LED on even counts."""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import Bool
from std_msgs.msg import UInt32

BEST_EFFORT = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)


class Talk(Node):
    """Subscribe to the board counter, publish the LED state."""

    def __init__(self):
        """Create the LED publisher and the counter subscription."""
        super().__init__('tutorial_host')
        self.pub = self.create_publisher(Bool, 'led', BEST_EFFORT)
        self.create_subscription(UInt32, 'count', self.on_count, BEST_EFFORT)

    def on_count(self, msg):
        """Light the LED while the counter is even."""
        self.pub.publish(Bool(data=msg.data % 2 == 0))


def main():
    """Spin until the reader stops the node."""
    rclpy.init()
    node = Talk()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
