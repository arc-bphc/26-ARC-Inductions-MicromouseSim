import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

class StudentSolver(Node):
    def __init__(self):
        super().__init__('student_solver')
        self.scan_sub = self.create_subscription(LaserScan, '/mouse/scan', self.scan_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/mouse/cmd_vel', 10)

    def scan_callback(self, msg):
        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]

        cmd = Twist()

        # -------------------------------
        # Dynamic State Initialization
        # -------------------------------
        if not hasattr(self, 'state'):
            self.state = "FOLLOW"

        # -------------------------------
        # Pure Sensor-Driven State Machine
        # -------------------------------
        
        # STATE 1: High-Speed Wall Following
        if self.state == "FOLLOW":
            # Left gap detected -> Take the turn
            if d_left > 0.80:
                self.state = "TURN_LEFT"

            # Front blocked (Dead end or corner) -> Pivot away
            elif d_front < 0.55:
                self.state = "TURN_RIGHT"

            # Safe to proceed -> Blast forward and actively center on the left wall
            else:
                cmd.linear.x = 2.0
                cmd.angular.z = (d_left - 0.50) * 4.0  # Aggressive P-Controller

        # STATE 2: Arc into Left Turns
        elif self.state == "TURN_LEFT":
            cmd.linear.x = 0.4
            cmd.angular.z = 1.5

            # Exit condition: Nose points down a new corridor, side points at the new wall
            if d_front > 0.85 and d_left < 0.75:
                self.state = "FOLLOW"
            
            # Safety: If curving left led us straight into a dead-end, pivot out
            elif d_front < 0.40:
                self.state = "TURN_RIGHT"

        # STATE 3: Pivot Right (Corners and Dead Ends)
        elif self.state == "TURN_RIGHT":
            # Pivot perfectly in place
            cmd.linear.x = 0.0
            cmd.angular.z = -2.0

            # Exit condition: Wait until the right pivot completely clears the corner
            if d_front > 0.85 and d_left < 0.75:
                self.state = "FOLLOW"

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
