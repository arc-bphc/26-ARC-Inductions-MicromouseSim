import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

TOP_SPEED = 8
ACCELARATION = 7
TURN_SPEED = 5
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

        self.turning = False
        self.turn_direction = 0.0
        self.turn_end = 0.0

        self.get_logger().info("Micromouse solver started.")

    def start_turn(self, direction):
        self.turning = True
        self.turn_direction = direction
        self.turn_end = time.monotonic() + 2.10

    def scan_callback(self, msg):
        left = msg.ranges[0]
        front = msg.ranges[1]
        right = msg.ranges[2]

        cmd = Twist()

        WALL = 0.75
        OPEN = 0.95

        if self.turning:
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_direction

            if time.monotonic() >= self.turn_end:
                self.turning = False
                self.turn_direction = 0.0

            self.cmd_pub.publish(cmd)
            return

        if left > OPEN:
            self.start_turn(0.75)
            cmd.angular.z = 0.75

        elif front < WALL:
            self.start_turn(-0.75)
            cmd.angular.z = -0.75

        elif right < WALL:
            cmd.linear.x = 0.55
            error = 0.50 - left
            cmd.angular.z = error * 1.5

        else:
            cmd.linear.x = 0.55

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
