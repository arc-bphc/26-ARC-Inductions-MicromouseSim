"""
ARC Micromouse Solver — Left-Hand Rule Algorithm
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

# ==========================================
# STAT BUDGET (MUST SUM TO EXACTLY 30)
# ==========================================
TOP_SPEED = 8
ACCELARATION = 7
TURN_SPEED = 5
SENSOR_RANGE = 10

class StudentSolver(Node):
    def __init__(self):
        super().__init__('student_solver')

        # Subscriber to read sensor values (Left, Front, Right)
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/mouse/scan',
            self.scan_callback,
            10
        )

        # Publisher to send movement commands
        self.cmd_pub = self.create_publisher(
            Twist,
            '/mouse/cmd_vel',
            10
        )

        self.get_logger().info("Student Solver Node initialized successfully.")
        self.get_logger().info(f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELARATION}, Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}")

    def scan_callback(self, msg):
        """
        Runs at 20 Hz upon receiving sensor readings.
        msg.ranges[0] -> Left ray distance
        msg.ranges[1] -> Front ray distance
        msg.ranges[2] -> Right ray distance
        """
        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]

        cmd = Twist()

        # Thresholds and P-controller parameters
        FRONT_CLEAR = 0.65   # Distance ahead considered open
        SIDE_OPEN   = 0.85   # Distance to side considered an opening
        HUG_TARGET  = 0.5    # Target distance from left wall (center of cell)
        STEER_GAIN  = 3.0    # Steering gain for wall-hugging

        # -----------------------------------------------------------------
        # Left-Hand Rule Logic (Priority-based wall follower)
        # -----------------------------------------------------------------
        if d_left > SIDE_OPEN:
            # 1. Left corridor opens -> Turn left
            cmd.linear.x = 0.3
            cmd.angular.z = 1.2

        elif d_front > FRONT_CLEAR:
            # 2. Corridor open ahead -> Advance while centering relative to left wall
            cmd.linear.x = 0.5
            error = d_left - HUG_TARGET
            cmd.angular.z = error * STEER_GAIN

        elif d_right > SIDE_OPEN:
            # 3. Left & Front blocked -> Turn right
            cmd.linear.x = 0.2
            cmd.angular.z = -1.2

        else:
            # 4. Dead end -> Pivot clockwise in place
            cmd.linear.x = 0.0
            cmd.angular.z = -1.5
        # -----------------------------------------------------------------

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