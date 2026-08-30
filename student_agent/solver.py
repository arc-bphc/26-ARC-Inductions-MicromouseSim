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
TOP_SPEED = 7
ACCELARATION = 7
TURN_SPEED = 6
SENSOR_RANGE = 10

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

        #-------- UPDATED LOGIC (WITH CORNER CLEARANCE FIXED) --------- 
        # 1. Initialize persistent state tracking variables on the first loop execution
        if not hasattr(self, 'turn_counter'):
            self.turn_counter = 0
            self.action_ticks = 0
            self.action_type = "NONE"

        # 2. Check if the robot is currently executing a timed mechanical maneuver
        if self.action_ticks > 0:
            self.action_ticks -= 1
            
            if self.action_type == "TURN_LEFT":
                cmd.linear.x = 0.0
                cmd.angular.z = 1.57  # Sharp spin Left in place
                
            elif self.action_type == "CLEAR_WALL":
                cmd.linear.x = 0.4    # Explicitly drive straight forward out of the tight corridor
                cmd.angular.z = 0.0   # Keep steering perfectly locked straight
                if self.action_ticks == 0:
                    # Once clear of the lip, queue up the actual physical right-hand pivot
                    self.action_ticks = 20
                    self.action_type = "TURN_RIGHT"
                    
            elif self.action_type == "TURN_RIGHT":
                cmd.linear.x = 0.15   # Gentle forward crawl to safely round the exterior corner radius
                cmd.angular.z = -1.57 # Sharp spin Right
            
            if self.action_ticks == 0 and self.action_type != "TURN_RIGHT":
                self.action_type = "NONE"

        # 3. Standard Pledge Algorithm Decision Tree
        else:
            if self.turn_counter == 0:
                # --- CRUISE MODE ---
                if d_front < 0.65:
                    self.turn_counter += 1
                    self.action_ticks = 20  
                    self.action_type = "TURN_LEFT"
                    cmd.linear.x = 0.0
                    cmd.angular.z = 1.57
                else:
                    cmd.linear.x = 0.5
                    cmd.angular.z = 0.0
            else:
                # --- AVOIDANCE MODE ---
                if d_front < 0.65:
                    # Inner corner detected: Stop immediately and face left
                    self.turn_counter += 1
                    self.action_ticks = 20
                    self.action_type = "TURN_LEFT"
                    cmd.linear.x = 0.0
                    cmd.angular.z = 1.57
                    
                elif d_right > 1.1:  # Increased threshold to strictly confirm full wall drop-off
                    # Outer corner detected: DO NOT turn yet! Push forward to clear the corner lip.
                    self.turn_counter -= 1
                    self.action_ticks = 5  # Drive straight forward for 5 ticks (~0.25s) first
                    self.action_type = "CLEAR_WALL"
                    cmd.linear.x = 0.4
                    cmd.angular.z = 0.0
                    
                else:
                    # Straight Wall Hugging: Proportional steering controller
                    cmd.linear.x = 0.5
                    target_distance = 0.45 # Slightly pulled in to stay safe from left walls
                    error = d_right - target_distance
                    cmd.angular.z = -error * 4.0  # Tightened error gain for responsive corrections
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

