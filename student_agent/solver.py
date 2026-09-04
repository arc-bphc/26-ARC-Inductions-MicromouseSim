"""
Student Solver - Left Hand Wall Following
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


# ==========================================
# These four parameters MUST add up to exactly 30!
# ==========================================
TOP_SPEED = 8
ACCELARATION = 7
TURN_SPEED = 5
SENSOR_RANGE = 10


class StudentSolver(Node):

    def __init__(self):
        super().__init__('student_solver')

        # Read L/F/R sensor data
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/mouse/scan',
            self.scan_callback,
            10
        )

        # Send movement commands
        self.cmd_pub = self.create_publisher(
            Twist,
            '/mouse/cmd_vel',
            10
        )

        # State used while making a 90-degree turn
        self.turning = False
        self.turn_direction = 0

        self.get_logger().info(
            "Student Solver Node initialized successfully."
        )

        self.get_logger().info(
            f"Stats -> Speed: {TOP_SPEED}, "
            f"Accel: {ACCELARATION}, "
            f"Turn: {TURN_SPEED}, "
            f"Range: {SENSOR_RANGE}"
        )

    def scan_callback(self, msg):

        # ------------------------------------------
        # Read the three sensors
        # ------------------------------------------

        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]

        cmd = Twist()

        # ------------------------------------------
        # Safety thresholds
        # ------------------------------------------

        FRONT_BLOCKED = 0.55
        SIDE_OPEN = 0.80

        # ------------------------------------------
        # LEFT-HAND WALL FOLLOWING
        #
        # Priority:
        #
        # 1. If left is open -> turn left
        # 2. Else if front is open -> go forward
        # 3. Else if right is open -> turn right
        # 4. Else -> turn around
        # ------------------------------------------

        # If we are currently turning,
        # continue turning until the front becomes open.
        if self.turning:

            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_direction

            # Once the front is sufficiently open,
            # finish the turn.
            if d_front > 0.75:
                self.turning = False
                self.turn_direction = 0.0

        else:

            # --------------------------------------
            # 1. LEFT IS OPEN
            # --------------------------------------

            if d_left > SIDE_OPEN:

                self.turning = True
                self.turn_direction = 0.75

                cmd.linear.x = 0.0
                cmd.angular.z = 0.75

            # --------------------------------------
            # 2. FRONT IS OPEN
            # --------------------------------------

            elif d_front > FRONT_BLOCKED:

                cmd.linear.x = 0.8
                cmd.angular.z = 0.0

            # --------------------------------------
            # 3. RIGHT IS OPEN
            # --------------------------------------

            elif d_right > SIDE_OPEN:

                self.turning = True
                self.turn_direction = -0.75

                cmd.linear.x = 0.0
                cmd.angular.z = -0.75

            # --------------------------------------
            # 4. DEAD END
            # --------------------------------------

            else:

                self.turning = True
                self.turn_direction = -0.75

                cmd.linear.x = 0.0
                cmd.angular.z = -0.75

        # ------------------------------------------
        # Publish command
        # ------------------------------------------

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
