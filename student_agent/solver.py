"""
State-Machine Micromouse Solver with Timed Recovery
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import time

# Total Stat Points = 30
TOP_SPEED = 5
ACCELARATION = 6
TURN_SPEED = 9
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
        
        # State tracking variables
        self.state = "WALL_FOLLOW"
        self.state_end_time = 0.0

        self.get_logger().info("Robust Timed State Machine Solver Initialized.")

    def scan_callback(self, msg):
        current_time = time.time()
        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]

        cmd = Twist()

        # If executing a timed state lock, hold the current maneuver
        if current_time < self.state_end_time:
            if self.state == "TURN_LEFT":
                cmd.linear.x = -0.02  # Tiny reverse to pull back from corner
                cmd.angular.z = 1.8   # Aggressive left spin
            elif self.state == "TURN_RIGHT":
                cmd.linear.x = 0.20   # Crawl forward into turn
                cmd.angular.z = -1.4  # Sharp right turn
            self.cmd_pub.publish(cmd)
            return

        # -------------------------------------------------------------
        # STATE EVALUATION (Executed only when no timer is active)
        # -------------------------------------------------------------

        # 1. FRONT OBSTACLE TRAP (Front blocked -> Force timed left turn lock)
        if d_front < 0.60:
            self.state = "TURN_LEFT"
            self.state_end_time = current_time + 0.6  # Lock left turn for 0.6 seconds
            cmd.linear.x = 0.0
            cmd.angular.z = 1.8

        # 2. OPENING ON RIGHT (Right open AND front clear -> Force timed right turn lock)
        elif d_right > 0.85 and d_front >= 0.70:
            self.state = "TURN_RIGHT"
            self.state_end_time = current_time + 0.5  # Lock right turn for 0.5 seconds
            cmd.linear.x = 0.20
            cmd.angular.z = -1.4

        # 3. NORMAL WALL FOLLOWING (Proportional steering along right wall)
        else:
            self.state = "WALL_FOLLOW"
            cmd.linear.x = 0.45
            
            # Keep ~0.45m away from right wall
            error = 0.45 - d_right
            kp = 2.0
            cmd.angular.z = kp * error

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
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()