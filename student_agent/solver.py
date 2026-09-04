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
ACCELARATION = 10
TURN_SPEED = 5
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
        
        #logic-----------------------------------------------------
        if not hasattr(self, 'prev_error'):
            self.prev_error = 0.0
        if not hasattr(self, 'is_spinning'):
            self.is_spinning = False        # checks if we're currently pivoting in place
        if not hasattr(self, 'turn_direction'):
            self.turn_direction = 1         
        if not hasattr(self, 'spin_ticks'):
            self.spin_ticks = 0             # how many times we've been spinning for

        base_speed = 0.20 + 0.035 * TOP_SPEED   # cruise speed
        turn_gain = 1.0 + 0.15 * TURN_SPEED     # max turn authority
        kp = 2.0 + 0.10 * SENSOR_RANGE          # proportional gain
        kd = 1.2                                # derivative gain (damping)

        side_target = 0.5           # ideal distance to keep from the left wall

   
        front_enter = 0.55   # start pivoting once the wall gets this close
        front_exit = 0.65    # resume driving once it's just a bit more open
        max_spin_ticks = 100  

        # Start spinning if we're not already, and the wall just got close.
        if not self.is_spinning and d_front < front_enter:
            self.is_spinning = True
            self.turn_direction = 1 if d_left > d_right else -1
            self.spin_ticks = 0

        # Stop spinning once the front is clear, OR as a hard safety net if
        # we've been spinning way longer than a single rotation should ever take

        if self.is_spinning:
            self.spin_ticks += 1
            if d_front > front_exit or self.spin_ticks > max_spin_ticks:
                self.is_spinning = False
                self.spin_ticks = 0

        if self.is_spinning:
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_direction * turn_gain
            self.prev_error = 0.0  # reset PD memory, we're not wall-following right now

        else:
            error = d_left - side_target
            derivative = error - self.prev_error
            self.prev_error = error

            turn = (kp * error) + (kd * derivative)
            turn = max(-turn_gain, min(turn_gain, turn))  # clamp

            cmd.angular.z = turn
            # Slow down proportionally to how hard we're turning, AND how
            # close the front wall is, so we don't speed into a passage right after finishing a pivot.
            speed_factor = max(0.4, 1.0 - abs(turn) / turn_gain)
            front_factor = min(1.0, d_front / front_exit)
            cmd.linear.x = base_speed * speed_factor * front_factor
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