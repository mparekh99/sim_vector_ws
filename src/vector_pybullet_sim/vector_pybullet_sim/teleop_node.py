#!/usr/bin/env python3
import threading
import select
import sys, termios, tty
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

MOVE_STEP = 0.1    # Linear speed (m/s)
TURN_STEP = 5.0    # Angular speed (rad/s)

class TeleopNode(Node):
    def __init__(self):
        super().__init__('teleop_node')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.msg = Twist()
        self.last_key = None

    def run(self):
        print("Use WASD to move, X to stop, Ctrl+C to quit")
        # Start a separate thread to read keyboard input
        threading.Thread(target=self.read_keys, daemon=True).start()

        rate_hz = 20
        while rclpy.ok():
            # Update cmd_vel based on last key pressed
            if self.last_key == 'w':
                self.msg.linear.x = MOVE_STEP
                self.msg.angular.z = 0.0
            elif self.last_key == 's':
                self.msg.linear.x = -MOVE_STEP
                self.msg.angular.z = 0.0
            elif self.last_key == 'a':
                self.msg.linear.x = 0.0
                self.msg.angular.z = TURN_STEP
            elif self.last_key == 'd':
                self.msg.linear.x = 0.0
                self.msg.angular.z = -TURN_STEP
            elif self.last_key == 'x':
                self.msg.linear.x = 0.0
                self.msg.angular.z = 0.0
            else:
                # No key pressed, stop the robot
                self.msg.linear.x = 0.0
                self.msg.angular.z = 0.0

            # Publish the cmd_vel
            self.pub.publish(self.msg)
            time.sleep(1/rate_hz)

    def read_keys(self):
        """Continuously read keys in a separate thread."""
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            while True:
                if select.select([sys.stdin], [], [], 0.1)[0]:
                    self.last_key = sys.stdin.read(1).lower()
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)

def main(args=None):
    rclpy.init(args=args)               # Initialize ROS2
    node = TeleopNode()                 # Create the teleop node
    try:
        node.run()                      # Run the key-reading loop
    except KeyboardInterrupt:
        print("\nTeleop stopped by user")
    finally:
        node.destroy_node()             # Clean up the node
        rclpy.shutdown()                # Shutdown ROS2

if __name__ == "__main__":
    main()