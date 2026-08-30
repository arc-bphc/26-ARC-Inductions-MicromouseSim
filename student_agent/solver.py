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
TOP_SPEED    = 6    
ACCELERATION = 7    
TURN_SPEED   = 8   
SENSOR_RANGE = 9   

FRONT_BLOCK = 0.65   # start pivoting when the front gets this close
FRONT_CLEAR = 0.95   # keep pivoting until the front is at least this open (hysteresis)
LEFT_OPEN   = 0.80   # left beam beyond this => opening on the left, curve into it
WALL_MIN    = 0.35   # left beam under this => pinned to the wall, steer away
CRUISE_SPD  = 0.35   # forward speed while wall-following
CORNER_SPD  = 0.25   # forward speed while curving around a left opening
PIVOT_CMD   = 1.0    # requested turn rate (the sim clamps it to max_turn_rate)
KP_WALL     = 3.0    # P-gain for the left-wall distance controller
STEER_CLAMP = 0.8    # cap on the wall-follow steering command

class StudentSolver(Node):
    def __init__(self):
        super().__init__('student_solver')
        
        self._pivoting = False   # True while rotating in place to clear the front
        self._spin_dir = 0.0     # committed pivot direction (+1 = turnes left, -1 = turnes right)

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
        self.get_logger().info(f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELERATION}, Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}")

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
        
        #-------- DEMO LOGIC, REMOVE THIS AND WRITE YOUR OWN ---------
        if self._pivoting:
            if d_front > FRONT_CLEAR:
                self._pivoting = False
                self._spin_dir = 0.0
        else:
            if d_front < FRONT_BLOCK:
                self._pivoting = True
                # commit once, toward whichever side is more open
                self._spin_dir = 1.0 if d_left >= d_right else -1.0

        # --- act ---
        if self._pivoting:
            # 1. Front blocked: rotate in place, one committed direction, until clear.
            cmd.linear.x = 0.0
            cmd.angular.z = self._spin_dir * PIVOT_CMD

        elif d_left > LEFT_OPEN:
            # 2. Left wall fell away: curve left to follow it around the corner.
            cmd.linear.x = CORNER_SPD
            cmd.angular.z = PIVOT_CMD

        else:
            # 3. Wall-follow: hold the left wall at 0.5.
            cmd.linear.x = CRUISE_SPD
            if d_left < WALL_MIN:
                cmd.angular.z = -STEER_CLAMP          # pinned: ease off the wall
            else:
                error = d_left - 0.5
                cmd.angular.z = max(-STEER_CLAMP, min(STEER_CLAMP, KP_WALL * error))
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

