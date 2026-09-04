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
TOP_SPEED = 9
ACCELARATION = 6
TURN_SPEED = 8
SENSOR_RANGE = 7

class StudentSolver(Node):
    def __init__(self):
        super().__init__('student_solver')
        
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
        
        #if front is blocked, spin left
        if d_front < 0.65:
            cmd.linear.x = -0.1  #to go backwards a bit
            cmd.angular.z = 2.5  # Spin left
            
        #if right is too close, turn left
        elif d_right > 0.9:
            cmd.linear.x = 0.6
            cmd.angular.z = -1.8   # Turn right
            
        #Wall hugging -> P-Controller
        else:
            cmd.linear.x = 0.8
            
            # The cell is 1.0 units wide. Perfect center is 0.5.
            target_distance = 0.5 
            error = target_distance - d_right
            
            # Multiply error by a gain to steer back to the center
            cmd.angular.z = max(-2.5, min(2.5, error * 5))  #now the angular speed will be in the [-2.5, 2.5] range

        
        #-----------------------------------------------------------------
            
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

