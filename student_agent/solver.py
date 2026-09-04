import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

# ==========================================
# These four parameters MUST add up to exactly 30!
# ==========================================
TOP_SPEED = 7
ACCELARATION = 8
TURN_SPEED = 9
SENSOR_RANGE = 6

# Constants
MAX_RANGE = 5.0        # clamp sensor readings to this (kills inf/nan)
CRUISE = 0.45          # forward speed in a corridor
TURN_RATE = 1.5        # pivot speed (rad/s if angular.z is rad/s)
TURN_TICKS = 21        # ticks for a 90 deg pivot: (pi/2) / TURN_RATE / 0.05
TICKS_PER_CELL = 44    # ticks to cross one cell: 1.0 / (CRUISE * 0.05)

WALL_SEEN = 0.75       # reading below this means there IS a wall that side
OPEN_LEFT = 0.90       # left reading above this means an opening (turn left)
FRONT_BLOCKED = 0.55   # front reading below this means a wall ahead

KP = 2.5               # centring: how hard to steer back to the middle
KD = 6.0               # centring: damping, stops the weaving
MAX_CORRECTION = 1.2   # cap on centring steer, so it never spins in place


class StudentSolver(Node):
    def __init__(self):
        super().__init__('student_solver')

        self.scan_sub = self.create_subscription(
            LaserScan, '/mouse/scan', self.scan_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/mouse/cmd_vel', 10)

        # state machine 
        self.state = "FOLLOW"
        self.ticks = 0          # counts down inside timed states
        self.turn_dir = 1.0     # +1 = left/CCW, -1 = right/CW
        self.prev_error = 0.0   # for the D term in the centring controller

        self.get_logger().info("Student Solver Node initialized successfully.")
        self.get_logger().info(
            f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELARATION}, "
            f"Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}")

    def clamp(self, value):
        # nan check, then range check
        if value != value or value > MAX_RANGE:  
            return MAX_RANGE
        return max(0.0, value)

    # For keeping the robot in the middle of the corridor, a PD controller.
    def centring_steer(self, d_left, d_right):
        left_wall = d_left < WALL_SEEN
        right_wall = d_right < WALL_SEEN

        if left_wall and right_wall:
            error = d_left - d_right          
        elif left_wall:
            error = d_left - 0.5
        elif right_wall:
            error = 0.5 - d_right
        else:
            error = 0.0                       

        derivative = error - self.prev_error
        self.prev_error = error

        steer = KP * error + KD * derivative
        return max(-MAX_CORRECTION, min(MAX_CORRECTION, steer))

    def start_turn(self, direction):
        self.state = "TURN"
        self.turn_dir = direction
        self.ticks = TURN_TICKS

    def scan_callback(self, msg):
        d_left = self.clamp(msg.ranges[0])
        d_front = self.clamp(msg.ranges[1])
        d_right = self.clamp(msg.ranges[2])

        cmd = Twist()

        if self.state == "TURN":
            cmd.linear.x = 0.0
            cmd.angular.z = TURN_RATE * self.turn_dir
            self.ticks -= 1
            if self.ticks <= 0:
                # After a LEFT turn we must leave this cell before deciding
                # again. After a RIGHT turn the old front wall is now on our
                # left, so it is safe to go straight back to FOLLOW, and if
                # the front is still blocked we simply pivot right again,
                # which is how a dead end becomes a 180.
                if self.turn_dir > 0:
                    self.state = "COMMIT"
                    self.ticks = TICKS_PER_CELL
                else:
                    self.state = "FOLLOW"
                self.prev_error = 0.0

        # Creep into the junction, then pivot left
        elif self.state == "ADVANCE":
            cmd.linear.x = CRUISE * 0.6
            cmd.angular.z = 0.0          # no centring, the left wall is gone
            self.ticks -= 1
            if self.ticks <= 0 or d_front < FRONT_BLOCKED:
                self.start_turn(+1.0)

        elif self.state == "COMMIT":
            cmd.linear.x = CRUISE
            cmd.angular.z = self.centring_steer(d_left, d_right)
            self.ticks -= 1
            if self.ticks <= 0 or d_front < FRONT_BLOCKED:
                self.state = "FOLLOW"

        else:
            if d_left > OPEN_LEFT:
                # Opening on the left, don't turn yet we are at the leading
                # edge of it, so drive half a cell first to centre the body.
                self.state = "ADVANCE"
                self.ticks = TICKS_PER_CELL // 2
                cmd.linear.x = CRUISE * 0.6

            elif d_front < FRONT_BLOCKED:
                self.start_turn(-1.0)     # left blocked, front blocked -> right

            else:
                # Straight on, staying centred. Ease off near a wall ahead.
                speed = CRUISE
                if d_front < 1.0:
                    speed = CRUISE * 0.6
                cmd.linear.x = speed
                cmd.angular.z = self.centring_steer(d_left, d_right)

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