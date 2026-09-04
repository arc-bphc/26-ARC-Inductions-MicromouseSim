"""
Write your own solver in the scan_callback function
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

# ==========================================
# These four parameters MUST add up to exactly 30!
# ==========================================
TOP_SPEED = 10
ACCELARATION = 10
TURN_SPEED = 5
SENSOR_RANGE = 5


class StudentSolver(Node):
    def __init__(self):
        super().__init__("student_solver")

        self.scan_sub = self.create_subscription(
            LaserScan, "/mouse/scan", self.scan_callback, 10
        )

        # publisher to send movement commands
        self.cmd_pub = self.create_publisher(Twist, "/mouse/cmd_vel", 10)

        self.get_logger().info("Student Solver Node initialized successfully.")
        self.get_logger().info(
            f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELARATION}, Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}"
        )

    def scan_callback(self, msg):
        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]

        cmd = Twist()
        KP = 3
        DEISRED_WALL_DIST = 0.40
        SAFE_FRONT_DIST = 0.45
        OPEN_RIGHT_DIST = 0.7

        if d_front < SAFE_FRONT_DIST:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.30 * TURN_SPEED

        elif d_right > OPEN_RIGHT_DIST:
            cmd.linear.x = 0.03 * TOP_SPEED
            cmd.angular.z = -0.24 * TURN_SPEED

        else:
            cmd.linear.x = 0.05 * TOP_SPEED
            error = d_right - DEISRED_WALL_DIST
            steering = -KP * error
            cmd.angular.z = max(-1.0, min(1.0, steering))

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


if __name__ == "__main__":
    main()
