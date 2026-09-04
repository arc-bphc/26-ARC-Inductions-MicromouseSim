"""
Write your own solver in the scan_callback function
"""

import rclpy # pyright: ignore[reportMissingImports]
from rclpy.node import Node # pyright: ignore[reportMissingImports]
from sensor_msgs.msg import LaserScan # pyright: ignore[reportMissingImports]
from geometry_msgs.msg import Twist  # pyright: ignore[reportMissingImports]

TOP_SPEED = 8
ACCELARATION = 5
TURN_SPEED = 7
SENSOR_RANGE = 10

if TOP_SPEED + ACCELARATION + TURN_SPEED + SENSOR_RANGE != 30:
    raise ValueError("The four parameters must add up to exactly 30!")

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
        
       
        if d_front < 0.65:
            cmd.linear.x = 0.05
            if d_left <= d_right:
                cmd.angular.z = -2 
            else:
                cmd.angular.z = +2

        elif d_left > 0.8:
            cmd.linear.x = 0.3
            cmd.angular.z = - 1.8   

        else:
            cmd.linear.x = 0.5
            target_distance = 0.5 
            error = d_right - target_distance
            cmd.angular.z = - error * 3.0
            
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

