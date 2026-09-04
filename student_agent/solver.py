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
        
        # --- TUNED DISTANCE THRESHOLDS ---
        FRONT_BLOCKED = 0.50     # Distance to front wall before turning
        LEFT_OPENING  = 0.85     # Distance indicating an open left corridor
        RIGHT_OPENING = 0.85     # Distance indicating an open right corridor
        TARGET_DIST   = 0.50     # Ideal distance from the left wall

        # 1. DEAD-END OR SHARP CORNER: Front is blocked
        if d_front < FRONT_BLOCKED:
            cmd.linear.x = 0.0   # Stop forward motion to prevent clipping
            if d_right > 0.4:
                # Right is available: pivot smoothly right
                cmd.angular.z = -1.5
            else:
                # Both front and right are closed: pivot 180 degrees
                cmd.angular.z = -2.0

        # 2. LEFT OPENING DETECTED: Take the left turn
        elif d_left > LEFT_OPENING:
            # Move forward slowly while turning left into the opening
            cmd.linear.x = 0.25
            cmd.angular.z = 1.3

        # 3. HALLWAY DRIVING: Front is clear, follow the left wall
        else:
            # Steady cruising forward
            cmd.linear.x = 0.45

            # Proportional correction to stay centered in the corridor
            error = d_left - TARGET_DIST
            cmd.angular.z = error * 2.2
            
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

