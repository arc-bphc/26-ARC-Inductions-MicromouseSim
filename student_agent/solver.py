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
TOP_SPEED = 8
ACCELARATION = 7
TURN_SPEED = 5
SENSOR_RANGE = 10

class StudentSolver(Node):
    def __init__(self):
        super().__init__('student_solver')
        self.stuck_counter = 0 # I introduced a variable to count if its stuck, more on it further in the code.
        # subscriber to read sensor values (L,F,R)
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/mouse/scan',
            self.scan_callback,
            10
        )
        
        # publisher to send movement commands
        self.cmd_pub = self.create_publisher(
            Twist,
            '/mouse/cmd_vel',
            10
        )
        
        self.get_logger().info("Student Solver Node initialized successfully.")
        self.get_logger().info(f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELARATION}, Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}")

    def scan_callback(self, msg):
        """
        This function runs every time a new sensor reading is received (at 20 Hz).
        msg.ranges contains the distances:
        msg.ranges[0] -> Left ray distance
        msg.ranges[1] -> Front ray distance
        msg.ranges[2] -> Right ray distance
        """
        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]
        
        cmd = Twist()
        
        FRONT_THRESHOLD = 0.65
        LEFT_OPEN_THRESHOLD = 0.6
        P_GAIN = 2.0
        MAX_SPEED = 0.8
        MIN_SPEED = 0.2
        STUCK_THRESHOLD = 100
        BACKUP_SPEED = -0.2

        if d_front < FRONT_THRESHOLD:
            self.stuck_counter += 1
            if self.stuck_counter > STUCK_THRESHOLD:
                cmd.linear.x = BACKUP_SPEED
                cmd.angular.z = 0.0
            else:
                cmd.linear.x = 0.0
                cmd.angular.z = -1.5

        else:
            self.stuck_counter = 0
        
            if d_left > LEFT_OPEN_THRESHOLD:
                cmd.angular.z = 2.0
                cmd.linear.x = 0.4
            else:
                error = d_left - 0.5
                cmd.angular.z = error * P_GAIN  
            speed = MAX_SPEED * (1 - 0.5 * abs(cmd.angular.z)) #random value for now,(0.4) might change after a few experiments, directly affects the slowing near a turn.
            cmd.linear.x = max(speed, MIN_SPEED)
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

