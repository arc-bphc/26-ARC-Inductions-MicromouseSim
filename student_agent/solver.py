

"""
Online Wall-Hugging Micromouse Solver
=====================================
Strategy:
  1. Strict Left-Hand Rule wall following.
  2. Execute next move: timed pivot + timed forward + coast-to-stop
  3. Lateral P-correction during forward motion keeps heading aligned
     even if timed turns have tiny errors.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

# ==========================================
# These four parameters MUST add up to exactly 30!
# ==========================================
TOP_SPEED    = 8    
ACCELARATION = 10   
TURN_SPEED   = 10    
SENSOR_RANGE = 2    
# Total = 30 ✓

# ── Derived physics limits ───────────────────────────────────────────────────
_MAX_SPEED = TOP_SPEED    * 0.20   
_MAX_TURN  = TURN_SPEED   * 0.15   
_ACCEL     = ACCELARATION * 0.10   

# ── Navigation constants ─────────────────────────────────────────────────────
FWD_SPEED   = 0.80   # Increased cruise speed
WALL_THRESH = 0.70   
FRONT_STOP  = 0.58   
TARGET_WALL = 0.50   

# ── Timing (calculated from physics for a 1.0-unit cell) ────────────────────
_T_RAMP        = FWD_SPEED / _ACCEL                          
_D_RAMP        = 0.5 * FWD_SPEED * _T_RAMP                  
MOVE_FWD_SECS  = _T_RAMP + (1.0 - 2.0 * _D_RAMP) / FWD_SPEED   
MOVE_WAIT_SECS = _T_RAMP * 1.20                              

TURN_90_SECS   = (math.pi / 2.0) / _MAX_TURN * 1.02         

# ── Goal & map constants ─────────────────────────────────────────────────────
GOAL_SET = frozenset({(7, 7), (7, 8), (8, 7), (8, 8)})
MAZE_SZ  = 16

NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
_DR = {NORTH:  1, EAST:  0, SOUTH: -1, WEST:  0}
_DC = {NORTH:  0, EAST:  1, SOUTH:  0, WEST: -1}
_OPP = {NORTH: SOUTH, SOUTH: NORTH, EAST: WEST, WEST: EAST}

_SENSOR_DIRS = {
    NORTH: (WEST,  NORTH, EAST ),
    EAST:  (NORTH, EAST,  SOUTH),
    SOUTH: (EAST,  SOUTH, WEST ),
    WEST:  (SOUTH, WEST,  NORTH),
}

# ── Solver node ─────────────────────────────────────────────────────────────

class StudentSolver(Node):
    AT_CELL   = 0   
    TURNING   = 1   
    MOVE_FWD  = 2   
    MOVE_WAIT = 3   

    def __init__(self):
        super().__init__('student_solver')
        self.scan_sub = self.create_subscription(
            LaserScan, '/mouse/scan', self.scan_callback, 10)
        self.cmd_pub = self.create_publisher(
            Twist, '/mouse/cmd_vel', 10)

        self.row  = 1
        self.col  = 1
        self.face = NORTH   

        self.state       = self.AT_CELL
        self.timer       = 0.0
        self.target_face = NORTH
        self.prev_ns = None

        total = TOP_SPEED + ACCELARATION + TURN_SPEED + SENSOR_RANGE
        self.get_logger().info("=== Wall-Hugging Solver ===")
        self.get_logger().info(
            f"Stats  → SPD:{TOP_SPEED}  ACC:{ACCELARATION}  "
            f"TRN:{TURN_SPEED}  SNS:{SENSOR_RANGE}  (total={total})")
        self.get_logger().info(
            f"Timing → turn_90:{TURN_90_SECS:.2f}s  "
            f"move_fwd:{MOVE_FWD_SECS:.2f}s  move_wait:{MOVE_WAIT_SECS:.2f}s  "
            f"(~{MOVE_FWD_SECS+MOVE_WAIT_SECS:.2f}s/cell)")

    def _dt(self) -> float:
        now = self.get_clock().now().nanoseconds
        if self.prev_ns is None:
            self.prev_ns = now
        dt = min((now - self.prev_ns) / 1e9, 0.10)
        self.prev_ns = now
        return dt

    def _map_walls(self, sensors: list):
        # Wall mapping is unnecessary for a pure wall-hugging algorithm.
        pass

    def _advance(self):
        self.row = max(0, min(MAZE_SZ - 1, self.row + _DR[self.face]))
        self.col = max(0, min(MAZE_SZ - 1, self.col + _DC[self.face]))

    def _next_dir(self, sensors: list):
        """Strict Left-Hand Rule wall following."""
        if (self.row, self.col) in GOAL_SET:
            return None

        dl, df, dr_s = sensors
        left_d, _, right_d = _SENSOR_DIRS[self.face]

        if dl > WALL_THRESH:
            return left_d         # Open left -> Turn left
        if df > WALL_THRESH:
            return self.face      # Open front -> Go straight
        if dr_s > WALL_THRESH:
            return right_d        # Open right -> Turn right
        return _OPP[self.face]    # Dead end -> U-turn

    def scan_callback(self, msg):
        sensors = list(msg.ranges[:3])   
        dt      = self._dt()
        cmd     = Twist()

        if self.state == self.AT_CELL:
            self._map_walls(sensors)

            next_d = self._next_dir(sensors)
            if next_d is None:
                self.cmd_pub.publish(cmd)
                return

            turns = (next_d - self.face) % 4   
            self.target_face = next_d

            if turns == 0:
                self.state = self.MOVE_FWD
                self.timer = MOVE_FWD_SECS
            else:
                self.state = self.TURNING
                self.timer = TURN_90_SECS if turns != 2 else TURN_90_SECS * 2.0
                cmd.angular.z = _MAX_TURN if turns == 3 else -_MAX_TURN

        elif self.state == self.TURNING:
            self.timer -= dt
            turns = (self.target_face - self.face) % 4
            cmd.linear.x  = 0.0
            cmd.angular.z = _MAX_TURN if turns == 3 else -_MAX_TURN
            if self.timer <= 0:
                self.face      = self.target_face
                self.state     = self.MOVE_FWD
                self.timer     = MOVE_FWD_SECS
                cmd.angular.z  = 0.0   

        elif self.state == self.MOVE_FWD:
            self.timer -= dt
            time_in_move = MOVE_FWD_SECS - self.timer   

            if sensors[1] < FRONT_STOP:
                if time_in_move > 0.40:
                    self._advance()
                    cmd.linear.x = 0.0
                    self.state   = self.MOVE_WAIT
                    self.timer   = MOVE_WAIT_SECS
                else:
                    self._map_walls(sensors)
                    cmd.linear.x = 0.0
                    self.state   = self.AT_CELL
            else:
                cmd.linear.x = FWD_SPEED
                dl, dr_s = sensors[0], sensors[2]
                if dl < WALL_THRESH and dr_s < WALL_THRESH:
                    cmd.angular.z = (dl - dr_s) * 0.5
                elif dl < WALL_THRESH:
                    cmd.angular.z = (dl - TARGET_WALL) * 1.5
                elif dr_s < WALL_THRESH:
                    cmd.angular.z = -(dr_s - TARGET_WALL) * 1.5

                if self.timer <= 0:
                    self._advance()
                    cmd.linear.x = 0.0
                    self.state   = self.MOVE_WAIT
                    self.timer   = MOVE_WAIT_SECS

        elif self.state == self.MOVE_WAIT:
            self.timer -= dt
            cmd.linear.x  = 0.0
            cmd.angular.z = 0.0
            if self.timer <= 0:
                self.state = self.AT_CELL

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = StudentSolver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
