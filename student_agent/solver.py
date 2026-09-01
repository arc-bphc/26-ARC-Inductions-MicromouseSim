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
TOP_SPEED = 6
ACCELARATION = 6
TURN_SPEED = 10
SENSOR_RANGE = 8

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
        self.mode = 'DRIVE'
        self.turn_dir = 1.0  
        self.burst_ticks = 0
    def scan_callback(self, msg):
        """
        This function runs every time a new sensor reading is received (at 20 Hz).
        msg.ranges contains the distances:
        msg.ranges[0] -> Left ray distance
        msg.ranges[1] -> Front ray distance
        msg.ranges[2] -> Right ray distance
        """
        cmd = Twist()

        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]
        
        
        CORRIDOR_OPEN = 1.30     
        FRONT_OBSTACLE = 0.70    
        CRITICAL_FRONT = 0.40    
        SIDE_MARGIN = 0.35       

        
        if self.mode == 'REVERSE':
            cmd.linear.x = -0.45
            cmd.angular.z = 0.0
            if d_front > 0.65 or (d_left > 0.45 and d_right > 0.45):
                self.mode = 'ALIGN_TURN'

       
        elif self.mode == 'ALIGN_TURN':
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_dir * 2.8  

            if d_front > 1.25:
                self.mode = 'BURST'
                self.burst_ticks = 6  

        
        elif self.mode == 'BURST':
            cmd.linear.x = 0.55
            cmd.angular.z = 0.0
            self.burst_ticks -= 1
            if self.burst_ticks <= 0 or d_front < FRONT_OBSTACLE:
                self.mode = 'DRIVE'

        
        else:
            if d_front < CRITICAL_FRONT or (d_left < 0.28 and d_right < 0.28):
                self.mode = 'REVERSE'
                self.turn_dir = 1.0 if d_left >= d_right else -1.0

            elif d_front < FRONT_OBSTACLE:
                self.mode = 'ALIGN_TURN'
                self.turn_dir = 1.0 if d_left >= d_right else -1.0

            else:
                cmd.linear.x = 0.75

                if d_left < SIDE_MARGIN:
                    cmd.angular.z = -2.2
                elif d_right < SIDE_MARGIN:
                    cmd.angular.z = 2.2
                elif d_left < CORRIDOR_OPEN and d_right < CORRIDOR_OPEN:
                    cmd.angular.z = 2.0 * (d_left - d_right)
                else:
                    cmd.angular.z = 0.0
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

