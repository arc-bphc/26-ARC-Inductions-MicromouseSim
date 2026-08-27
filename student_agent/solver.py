#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

# ==========================================
# STAT ALLOCATION (MUST TOTAL EXACTLY 30)
# ==========================================
TOP_SPEED = 8
ACCELERATION = 7
TURN_SPEED = 5
SENSOR_RANGE = 10

assert (TOP_SPEED + ACCELERATION + TURN_SPEED + SENSOR_RANGE) == 30, \
    "Error: Physical stats must sum to exactly 30 points!"


class MicromouseSolver(Node):
    def __init__(self):
        super().__init__('micromouse_solver')

        # Publisher for velocity commands
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Subscriber for LiDAR range values
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Thresholds for state decisions
        self.front_wall_threshold = 0.6
        self.ideal_side_distance = 0.5
        
        self.get_logger().info("Micromouse Solver Node Initialized.")

    def scan_callback(self, msg: LaserScan):
        cmd = Twist()

        # Extract sensor raycasts
        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]

        # Decision Tree: Navigation Logic
        if d_front < self.front_wall_threshold:
            # Wall ahead: Stop and rotate right
            cmd.linear.x = 0.0
            cmd.angular.z = -1.2
        elif d_left > (self.ideal_side_distance * 2.0):
            # Left side clear: Turn left to follow wall
            cmd.linear.x = 0.3 * (TOP_SPEED / 10.0)
            cmd.angular.z = 1.0
        else:
            # Corridor following: Use proportional control to center
            base_speed = 0.4 * (TOP_SPEED / 10.0)
            
            if d_left < SENSOR_RANGE and d_right < SENSOR_RANGE:
                steering_error = d_left - d_right
            else:
                steering_error = self.ideal_side_distance - d_left

            kp = 0.8
            cmd.linear.x = base_speed
            cmd.angular.z = max(-1.0, min(1.0, kp * steering_error))

        # Publish movement commands to the robot
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    solver = MicromouseSolver()
    try:
        rclpy.spin(solver)
    except KeyboardInterrupt:
        pass
    finally:
        solver.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
