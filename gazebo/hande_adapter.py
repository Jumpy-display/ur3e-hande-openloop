#!/usr/bin/env python3
"""Gazebo stand-in for the lab's Hand-E node (ur3e_mrc_robotiq): ur3/grip_command, True = open, False = close."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64

OPEN, CLOSED = 0.025, 0.0       # m, travel of each finger


class HandEAdapter(Node):
    def __init__(self):
        super().__init__('hande_adapter')
        self.target = OPEN
        self.fingers = self.create_publisher(Float64, '/hande/cmd', 10)
        self.create_subscription(Bool, 'ur3/grip_command', self.on_command, 10)
        self.create_timer(0.1, lambda: self.fingers.publish(Float64(data=self.target)))
        self.get_logger().info('listening on ur3/grip_command')

    def on_command(self, msg):
        self.target = OPEN if msg.data else CLOSED
        self.fingers.publish(Float64(data=self.target))
        self.get_logger().info('opening' if msg.data else 'closing')


def main():
    rclpy.init()
    try:
        rclpy.spin(HandEAdapter())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
