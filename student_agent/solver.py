"""
Robust Wall-Following Micromouse Solver
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

# Must sum up to exactly 30
TOP_SPEED = 9
ACCELARATION = 6
TURN_SPEED = 7
SENSOR_RANGE = 8


class StudentSolver(Node):
    def __init__(self):
        super().__init__('student_solver')
        
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/mouse/scan',
            self.scan_callback,
            10
        )
        self.cmd_pub = self.create_publisher(
            Twist,
            '/mouse/cmd_vel',
            10
        )

        # State tracking: 'FOLLOW', 'TURNING_RIGHT', 'TURNING_LEFT'
        self.state = 'FOLLOW'
        self.turn_ticks = 0

        self.get_logger().info("Student Solver Node initialized successfully.")

    def scan_callback(self, msg):
        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]

        cmd = Twist()

        # Wall detection thresholds based on 1.0 unit cell width
        WALL_THRESHOLD = 0.85
        FRONT_STOP = 0.60
        TARGET_DIST = 0.50

        # Execute persistent turn states to fully clear corner pegs
        if self.state == 'TURNING_RIGHT':
            cmd.linear.x = 0.15
            cmd.angular.z = -1.5  # Clockwise
            self.turn_ticks -= 1
            if self.turn_ticks <= 0:
                self.state = 'FOLLOW'
            self.cmd_pub.publish(cmd)
            return

        if self.state == 'TURNING_LEFT':
            cmd.linear.x = 0.0
            cmd.angular.z = 1.5   # Counter-clockwise
            self.turn_ticks -= 1
            if self.turn_ticks <= 0:
                self.state = 'FOLLOW'
            self.cmd_pub.publish(cmd)
            return

        # 1. Front blocked: determine turn direction
        if d_front < FRONT_STOP:
            cmd.linear.x = 0.0
            if d_right > WALL_THRESHOLD:
                # Right side open: spin right
                cmd.angular.z = -1.5
            elif d_left > WALL_THRESHOLD:
                # Left side open: spin left
                cmd.angular.z = 1.5
            else:
                # Dead-end (U-turn): spin right for a longer duration
                self.state = 'TURNING_RIGHT'
                self.turn_ticks = 8
                cmd.angular.z = -1.5

        # 2. Right opening detected: initiate right corner turn
        elif d_right > 0.95:
            self.state = 'TURNING_RIGHT'
            self.turn_ticks = 6
            cmd.linear.x = 0.2
            cmd.angular.z = -1.4

        # 3. Standard corridor following: hug the right wall using P-control
        elif d_right <= WALL_THRESHOLD:
            cmd.linear.x = 0.45
            error = d_right - TARGET_DIST
            # Steer right if too far from right wall, left if too close
            cmd.angular.z = -error * 2.8

        # 4. In case the right wall is absent, center against the left wall
        elif d_left <= WALL_THRESHOLD:
            cmd.linear.x = 0.45
            error = d_left - TARGET_DIST
            cmd.angular.z = error * 2.8

        # 5. Open space: cruise straight
        else:
            cmd.linear.x = 0.5
            cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = StudentSolver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
