import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

# ==========================================
# Physical Stats Configuration (SUM = 30)
# ==========================================
TOP_SPEED = 7
ACCELARATION = 6
TURN_SPEED = 7
SENSOR_RANGE = 10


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

        self.get_logger().info("Modular Reactive Solver initialized.")
        self.get_logger().info(
            f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELARATION}, Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}"
        )

    def track_left_wall(self, cmd, d_left, target_distance=0.5):
        #P Controller maintaining a steady target distance from the left wall
        error = d_left - target_distance

        # Proportional steering control with clamping
        cmd.angular.z = max(min(error * 2.8, 1.8), -1.8)
        
        # Speed scaling=> fast on straightaways, controlled on turns
        cmd.linear.x = max(0.25, 0.55 - abs(error) * 0.4)

    def handle_outer_corner(self, cmd):
        #controlled pivot around left-hand openings
        cmd.linear.x = 0.35
        cmd.angular.z = 1.35

    def scan_callback(self, msg):
        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]

        cmd = Twist()

        # Priority 1: Obstacle right ahead -> Spin clockwise in place
        if d_front < 0.60:
            cmd.linear.x = 0.0
            cmd.angular.z = -1.6

        # Priority 2: Left corner or opening -> Curve around outer wall
        elif d_left > 0.85:
            self.handle_outer_corner(cmd)

        # Priority 3: Dual-wall corridor -> Center between both walls
        elif d_left < 0.70 and d_right < 0.70:
            center_error = d_left - d_right
            cmd.linear.x = 0.50
            cmd.angular.z = center_error * 2.5

        # Priority 4: Single left wall present -> Wall-tracking P-Control
        else:
            self.track_left_wall(cmd, d_left)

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