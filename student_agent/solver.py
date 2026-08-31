"""
ARC Micromouse Induction 2026-2027 - Maze Solving Task
Name: Pradyumna Pathak
ID: 2025AAPS0291H

Drives a virtual mouse through a maze it has never seen and parks it in the
green 2x2 goal in the middle. It only has 3 distance sensors (left, front,
right) that update ~20 times a second.

The trick used here is left wall following. Imagine walking a hedge maze with
your left hand always touching the hedge and never letting go, you eventually
walk past every part of the maze including the exit. This maze is built with no
loops so that trick is guaranteed to reach the goal.

Only decide_move is my code, the ROS 2 wiring lower down came with the template.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


"""
1) Spend the 30 points.
4 physical stats, exactly 30 points to split, has to total 30 or the simulator
crashes on startup. 

Since this build follows a wall it turns at basically every cell, so i put most
points into turning and sensing and kept the top speed low so it doesnt
overshoot corners.
"""
TOP_SPEED = 5      # keep this low, wall following overshoots if its too fast
ACCELARATION = 8   # decent accel so it still gets up to speed quickly
TURN_SPEED = 10    # high, it pivots at every corner
SENSOR_RANGE = 7   # enough to see a few cells ahead


"""
2) Tuning knobs.
Plain numbers pulled out here so i can nudge behaviour without touching the
logic. A maze cell is 1.0 wide so a wall you drive next to sits about 0.5 away.
"""
WALL_IN_FRONT = 0.7       # front distance under this = a wall is blocking us
GAP_ON_LEFT = 0.9         # left distance over this = theres an opening to take
NICE_LEFT_DISTANCE = 0.5  # how far we want to stay off the left wall

CRUISE_SPEED = 0.55  # normal forward speed
CORNER_SPEED = 0.28  # slower while curving into a left opening

PIVOT_TURN = 1.4      # how hard we spin when stuck facing a wall
CORNER_TURN = 1.1     # how hard we turn while taking a left opening
STEER_STRENGTH = 3.0  # how hard we correct when drifting off the wall
MAX_STEER = 1.2       # never steer harder than this while wall following


def decide_move(distance_left, distance_front, distance_right):
    """
    3) The driving brain.
    Gets the 3 wall distances (bigger = more open space that way, smaller =
    wall is close) and returns:

        forward_speed  ->  0 stops, bigger drives faster
        turn_speed     ->  0 straight, positive turns left, negative turns right

    Everything is left wall following, just 3 cases.
    """

    # case 1) wall right in front. dont drive forward or we bump it, stop and
    # spin right on the spot till the way ahead opens up. turning right here
    # keeps our left hand on the wall.
    if distance_front < WALL_IN_FRONT:
        return 0.0, -PIVOT_TURN

    # case 2) the left wall just vanished, so theres an opening there. to keep
    # following the wall we have to go into it. keep rolling forward while
    # turning left, otherwise we just spin in place and never enter the gap.
    if distance_left > GAP_ON_LEFT:
        return CORNER_SPEED, CORNER_TURN

    # case 3) wall on our left, road ahead is clear. drive forward and steer
    # gently to hold NICE_LEFT_DISTANCE off the wall.
    #   drifted too far from wall  -> steer left, back toward it
    #   drifted too close to wall  -> steer right, away from it
    drift = distance_left - NICE_LEFT_DISTANCE
    turn_speed = drift * STEER_STRENGTH
    turn_speed = max(-MAX_STEER, min(MAX_STEER, turn_speed))  # keep it gentle

    # ease off the gas if a wall is starting to show up ahead, gives us room to
    # react instead of arriving at the corner too fast.
    forward_speed = CRUISE_SPEED
    if distance_front < 1.5:
        forward_speed = CRUISE_SPEED * (distance_front / 1.5)

    return forward_speed, turn_speed


"""
4) ROS 2 wiring below this line. It listens for sensor messages, calls
decide_move for each one, and publishes the movement command back.
"""
class StudentSolver(Node):
    def __init__(self):
        super().__init__('student_solver')

        # subscriber, reads the sensor values (left, front, right)
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/mouse/scan',
            self.scan_callback,
            10,
        )

        # publisher, sends the movement commands out
        self.cmd_pub = self.create_publisher(
            Twist,
            '/mouse/cmd_vel',
            10,
        )

        self.get_logger().info("Student Solver Node initialized successfully.")
        self.get_logger().info(
            f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELARATION}, "
            f"Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}"
        )

    def scan_callback(self, msg):
        """
        Runs every time a new sensor reading comes in (about 20 times a second).
        msg.ranges[0] is the left distance, [1] is front, [2] is right.
        """
        distance_left = msg.ranges[0]
        distance_front = msg.ranges[1]
        distance_right = msg.ranges[2]

        # ask the brain what to do with this reading
        forward_speed, turn_speed = decide_move(
            distance_left, distance_front, distance_right
        )

        # pack it into the message shape ROS wants and send it
        cmd = Twist()
        cmd.linear.x = float(forward_speed)
        cmd.angular.z = float(turn_speed)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = StudentSolver()
    try:
        rclpy.spin(node)   # keep running till Ctrl+C
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
