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
        
        if not hasattr(self, 'turn_counter'):
            self.turn_counter = 0
            self.action_ticks = 0
            self.action_type = "NONE"

        if self.action_ticks > 0:
            self.action_ticks -= 1
            # BUG: Forgetting to assign cmd values or update movement during ticks
            if self.action_ticks == 0:
                self.action_type = "NONE"
        else:
            if self.turn_counter == 0:
                if d_front < 0.65:
                    self.turn_counter += 1
                    self.action_ticks = 20
                    self.action_type = "TURN_LEFT"
                    cmd.linear.x = 0.0
                    cmd.angular.z = 1.57
                else:
                    cmd.linear.x = 0.5
            else:
                if d_front < 0.65:
                    self.turn_counter += 1
                    self.action_ticks = 20
                    self.action_type = "TURN_LEFT"
                elif d_right > 0.85:
                    self.turn_counter -= 1
                    self.action_ticks = 20
                    self.action_type = "TURN_RIGHT"
                else:
                    cmd.linear.x = 0.5
        #-----------------------------------------------------------------

        turn_counter = 0
        action_ticks = 0
        action_type = "NONE"

        if action_ticks > 0:
            action_ticks -= 1
            if action_type == "TURN_LEFT":
                cmd.linear.x = 0.0
                cmd.angular.z = 1.57
            elif action_type == "TURN_RIGHT":
                cmd.linear.x = 0.20
                cmd.angular.z = -1.57
        else:
            if turn_counter == 0:
                if d_front < 0.65:
                    turn_counter += 1
                    action_ticks = 20
                    action_type = "TURN_LEFT"
                else:
                    cmd.linear.x = 0.5
            else:
                if d_front < 0.65:
                    turn_counter += 1
                    action_ticks = 20
                    action_type = "TURN_LEFT"
                elif d_right > 0.85:
                    turn_counter -= 1
                    action_ticks = 20
                    action_type = "TURN_RIGHT"
                else:
                    cmd.linear.x = 0.5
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

