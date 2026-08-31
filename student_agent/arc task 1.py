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

MAX_LINEAR_SPEED = 0.5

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

        self.heading_counter = 0
        
        # publisher to send movement commands
        self.cmd_pub = self.create_publisher(
            Twist,
            '/mouse/cmd_vel',
            10
        )
        
        self.get_logger().info("Student Solver Node initialized successfully.")
        self.get_logger().info(f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELARATION}, Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}")

        self.state = "FOLLOW"
        self.turn_direction = 0
        self.turn_count = 0

        #adaptive speed
    def get_speed(self, d_front, d_left, d_right):
        slowdown_dist = 1.5
        min_safe_dist = 0.4

        clear = (d_front - min_safe_dist) / (slowdown_dist - min_safe_dist)

        if clear > 1.0:
            clear = 1.0
        if clear < 0.0:
            clear = 0.0

        diff = abs(d_left - d_right)

        if diff > 1.0:
            diff = 1.0

        speed = MAX_LINEAR_SPEED * clear * (1 - 0.4 * diff)

        return speed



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

        self.get_logger().info(
            f"L={d_left:.2f}, F={d_front:.2f}, R={d_right:.2f}"
        )
        
        cmd = Twist()
        
        #-------- DEMO LOGIC, REMOVE THIS AND WRITE YOUR OWN ---------
        # 1. Front is blocked -> Pivot strictly in place (do not move forward!)
        # Increased threshold to 0.65 so it has room to spin without its 0.15 radius clipping the front wall
        #if d_front < 0.65:
           # cmd.linear.x = 0.0
            #cmd.angular.z = -1.5  # Spin clockwise (right)
            
        # 2. Left side is open -> Curve around the corner
        #elif d_left > 0.8:
         #   cmd.linear.x = 0.3
          #  cmd.angular.z = 1.2   # Turn left
            
        # 3. Wall hugging -> P-Controller
        #else:
         #   cmd.linear.x = 0.5
            
            # The cell is 1.0 units wide. Perfect center is 0.5.
          #  target_distance = 0.5 
           # error = d_left - target_distance
            
            # Multiply error by a gain to steer back to the center
            #cmd.angular.z = error * 3.0
        #-----------------------------------------------------------------
            
        if self.state == "TURNING":

            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_direction * 1.2

            if d_front > 0.45:
                if self.turn_direction == -1:
                    self.heading_counter += 1
                else:
                    self.heading_counter -= 1

            self.state = "FOLLOW"

        else:

            if self.heading_counter == 0 and d_front > 0.45:
                cmd.linear.x = 0.4
                cmd.angular.z = 0.0
            

            elif d_front < 0.35:

                cmd.linear.x = 0.0
                cmd.angular.z = 0.0

                if d_left > d_right:
                    self.turn_direction = 1 #left
                else: 
                    self.turn_direction = -1 #right

                self.state = "TURNING"

            else:

                cmd.linear.x = 0.4 # self.get_speed(d_front, d_left, d_right)
                w_left = 1.0 / max(0.05, d_left)
                w_right = 1.0 / max(0.05, d_right)
                steering_error = w_right - w_left
                
                cmd.angular.z = max(-1.2, min(1.2, steering_error * 0.25))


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
    #check 

