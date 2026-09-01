import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

# ==========================================
# These four parameters MUST add up to exactly 30!
# ==========================================
TOP_SPEED = 10
ACCELARATION = 5
TURN_SPEED = 5
SENSOR_RANGE = 10


class StudentSolver(Node):
    def __init__(self):
        super().__init__('student_solver')

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/mouse/scan',
            self.scan_callback,
            10,
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/mouse/cmd_vel',
            10,
        )

        # Controller state.  CRUISE makes wall-following decisions; a TURN
        # state owns the command until a complete cell-corner turn is done.
        self.mode = 'CRUISE'
        self.turn_sign = 0.0
        self.turn_goal = 0.0
        self.turn_angle = 0.0
        self.turn_cooldown = 0.0

        self.last_time = None
        self.filtered_left = None
        self.filtered_right = None
        self.previous_left_error = 0.0

        self.get_logger().info('Student Solver Node initialized successfully.')
        self.get_logger().info(
            f'Stats -> Speed: {TOP_SPEED} , Accel: {ACCELARATION} , '
            f'Turn: {TURN_SPEED} , Range: {SENSOR_RANGE} '
        )

    def scan_callback(self, msg):
        """Drive from the three distance readings supplied at 20 Hz.

        The maze is solved with the left-hand rule.  This is sufficient for
        the generated connected mazes and does not depend on knowing the map.
        A stateful pivot is important: if the mouse simply reacts to the
        current left ray, it can repeatedly turn at the same intersection.
        """
        # The supplied API has exactly three readings.  The defensive checks
        # also make a transient NaN/Inf harmless.
        readings = list(msg.ranges)
        raw_left = readings[0] if len(readings) > 0 else SENSOR_RANGE
        raw_front = readings[1] if len(readings) > 1 else SENSOR_RANGE
        raw_right = readings[2] if len(readings) > 2 else SENSOR_RANGE

        if not math.isfinite(raw_left) or raw_left < 0.0:
            raw_left = SENSOR_RANGE
        if not math.isfinite(raw_front) or raw_front < 0.0:
            raw_front = SENSOR_RANGE
        if not math.isfinite(raw_right) or raw_right < 0.0:
            raw_right = SENSOR_RANGE

        d_left = min(float(raw_left), float(SENSOR_RANGE))
        d_front = min(float(raw_front), float(SENSOR_RANGE))
        d_right = min(float(raw_right), float(SENSOR_RANGE))

        # A little filtering prevents a single noisy side ray from creating a
        # turn, while the front ray remains raw so collision avoidance wins.
        if self.filtered_left is None:
            self.filtered_left = d_left
            self.filtered_right = d_right
        else:
            self.filtered_left = 0.70 * self.filtered_left + 0.30 * d_left
            self.filtered_right = 0.70 * self.filtered_right + 0.30 * d_right

        now = self.get_clock().now().nanoseconds * 1.0e-9
        if self.last_time is None:
            dt = 0.05
        else:
            dt = now - self.last_time
        # A paused simulator or a delayed callback must not create a huge
        # virtual turn in one update.
        dt = max(0.0, min(dt, 0.10))
        self.last_time = now

        cmd = Twist()

        # Distances are measured from the mouse centre.  A value around 0.5 is
        # a wall in the adjacent one-unit cell; values above 0.78 indicate an
        # actual opening rather than normal sensor noise.
        WALL_DISTANCE = 0.50
        OPENING_DISTANCE = 0.78
        FRONT_STOP = 0.62
        FRONT_SLOW = 0.95
        TURN_RATE = 1.55
        HALF_TURN = 0.5 * math.pi
        U_TURN = math.pi

        # ---------------------------------------------------------------
        # Complete an already selected turn.  No new decision is made while
        # turning.  This avoids stopping at a diagonal angle when the front
        # ray first becomes clear.
        # ---------------------------------------------------------------
        turn_just_finished = False
        if self.mode != 'CRUISE':
            self.turn_angle += TURN_RATE * dt
            cmd.linear.x = 0.0
            cmd.angular.z = self.turn_sign * TURN_RATE

            # The minimum angle gives a reliable cell-corner pivot.  The
            # small sensor allowance handles a wall that is still visible at
            # the exact mathematical corner without allowing endless spins.
            if self.turn_angle >= self.turn_goal:
                if (
                    d_front < FRONT_STOP
                    and self.turn_angle < self.turn_goal + 0.35
                ):
                    pass
                else:
                    self.mode = 'CRUISE'
                    self.turn_cooldown = 1.10
                    self.turn_angle = 0.0
                    turn_just_finished = True
                    cmd.linear.x = 0.0
                    cmd.angular.z = 0.0

        # ---------------------------------------------------------------
        # Normal wall-following mode.
        # ---------------------------------------------------------------
        if self.mode == 'CRUISE' and not turn_just_finished:
            self.turn_cooldown = max(0.0, self.turn_cooldown - dt)

            # The left-hand rule is ordered deliberately.  At a junction,
            # left has priority over straight; at a blocked front, left also
            # has priority over right.  Thus the mouse keeps contact with the
            # same side of the maze rather than taking an arbitrary branch.
            # Use the current side ray for a discrete turn so a newly opened
            # branch is not hidden by the smoothing used for steering.
            left_open = d_left > OPENING_DISTANCE
            right_open = d_right > OPENING_DISTANCE

            if self.turn_cooldown <= 0.0 and left_open:
                self.mode = 'TURN_LEFT'
                self.turn_sign = 1.0
                self.turn_goal = HALF_TURN
                self.turn_angle = 0.0
                cmd.linear.x = 0.0
                cmd.angular.z = TURN_RATE

            elif d_front < FRONT_STOP:
                if right_open:
                    self.mode = 'TURN_RIGHT'
                    self.turn_sign = -1.0
                    self.turn_goal = HALF_TURN
                    self.turn_angle = 0.0
                    cmd.linear.x = 0.0
                    cmd.angular.z = -TURN_RATE
                else:
                    # No side opening: this is a dead end.  A 180-degree
                    # pivot is safer than trying to squeeze through a wall.
                    self.mode = 'TURN_RIGHT'
                    self.turn_sign = -1.0
                    self.turn_goal = U_TURN
                    self.turn_angle = 0.0
                    cmd.linear.x = 0.0
                    cmd.angular.z = -TURN_RATE

            else:
                # Cruise slowly while approaching a wall, and use the side
                # wall as a proportional steering reference.  The right wall
                # is used only when the left wall is absent during the short
                # post-turn lockout; this keeps the mouse centred in wide
                # portions of a maze without choosing a right branch.
                if d_front < FRONT_SLOW:
                    front_fraction = (FRONT_SLOW - d_front) / (
                        FRONT_SLOW - FRONT_STOP
                    )
                    front_fraction = max(0.0, min(1.0, front_fraction))
                    cmd.linear.x = 0.18 + 0.24 * (1.0 - front_fraction)
                else:
                    cmd.linear.x = 0.52

                left_is_wall = self.filtered_left < 1.15
                right_is_wall = self.filtered_right < 1.15

                if left_is_wall:
                    left_error = self.filtered_left - WALL_DISTANCE
                    left_derivative = (
                        left_error - self.previous_left_error
                    ) / max(dt, 0.02)
                    self.previous_left_error = left_error
                    # Positive angular velocity is a left turn.  A small
                    # derivative term damps the wall-following oscillation.
                    steer = 2.1 * left_error + 0.06 * left_derivative
                elif right_is_wall:
                    right_error = self.filtered_right - WALL_DISTANCE
                    steer = -2.1 * right_error
                    self.previous_left_error = 0.0
                else:
                    steer = 0.0
                    self.previous_left_error = 0.0

                # If the front is getting close, bias away from it before the
                # hard stop threshold is reached.  In a normal corridor this
                # also compensates for a slightly imperfect pivot.
                if d_front < FRONT_SLOW:
                    proximity = (FRONT_SLOW - d_front) / (
                        FRONT_SLOW - FRONT_STOP
                    )
                    if left_is_wall and not right_is_wall:
                        steer -= 0.55 * proximity
                    elif right_is_wall and not left_is_wall:
                        steer += 0.55 * proximity

                cmd.angular.z = max(-0.95, min(0.95, steer))

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = StudentSolver()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
