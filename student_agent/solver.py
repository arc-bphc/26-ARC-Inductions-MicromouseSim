"""
Online A* Mapping Micromouse Solver
=====================================
Strategy:
  1. Stop at each cell, scan walls into an online map
  2. Run A* from current cell to goal (Manhattan distance heuristic)
  3. Execute next move: timed pivot + timed forward + coast-to-stop
  4. Lateral P-correction during forward motion keeps heading aligned
     even if timed turns have tiny errors.

Physics used (mirrors sim_engine.py exactly):
  max_speed  = TOP_SPEED    × 0.20
  accel_rate = ACCELARATION × 0.10
  max_turn   = TURN_SPEED   × 0.15   (angular v is INSTANT — no angular accel)
"""

import math
import heapq

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

# ==========================================
# These four parameters MUST add up to exactly 30!
# ==========================================
TOP_SPEED    = 3    # max_speed  = 3  × 0.20 = 0.60 m/s
ACCELARATION = 10   # accel_rate = 10 × 0.10 = 1.00 m/s²  ← high so we ramp fast
TURN_SPEED   = 9    # max_turn   = 9  × 0.15 = 1.35 rad/s
SENSOR_RANGE = 8    # max_range  = 8  × 0.40 = 3.20 units
# Total = 30 ✓

# ── Derived physics limits ───────────────────────────────────────────────────
_MAX_SPEED = TOP_SPEED    * 0.20   # 0.60 m/s
_MAX_TURN  = TURN_SPEED   * 0.15   # 1.35 rad/s
_ACCEL     = ACCELARATION * 0.10   # 1.00 m/s²

# ── Navigation constants ─────────────────────────────────────────────────────
FWD_SPEED   = 0.50   # commanded cruise speed (kept < _MAX_SPEED)
WALL_THRESH = 0.70   # sensor < this  → wall present in that direction
FRONT_STOP  = 0.58   # sensor[front] < this → brake early (unexpected wall)
TARGET_WALL = 0.50   # desired distance from a visible side wall

# ── Timing (calculated from physics for a 1.0-unit cell) ────────────────────
#
#   Traversing one cell: accelerate → cruise → decelerate (stop-to-stop)
#
#   Phase durations for FWD_SPEED=0.50, accel=1.00:
#     t_ramp  = 0.50 / 1.00 = 0.50 s   (accel OR decel leg)
#     d_ramp  = ½ × 0.50 × 0.50 = 0.125 m
#     d_cruise = 1.00 − 2×0.125 = 0.750 m
#     t_cruise = 0.750 / 0.50   = 1.50 s
#     t_fwd   = t_ramp + t_cruise = 2.00 s  ← command forward for this long
#     t_coast = t_ramp × 1.2    = 0.60 s  ← then let it coast to zero
#
_T_RAMP        = FWD_SPEED / _ACCEL                          # 0.50 s
_D_RAMP        = 0.5 * FWD_SPEED * _T_RAMP                  # 0.125 m
MOVE_FWD_SECS  = _T_RAMP + (1.0 - 2.0 * _D_RAMP) / FWD_SPEED   # 2.00 s
MOVE_WAIT_SECS = _T_RAMP * 1.20                              # 0.60 s

#   90° pivot: angular v is instant, so exact.
#   π/2 / 1.35 ≈ 1.163 s  (+2% tiny safety margin)
TURN_90_SECS   = (math.pi / 2.0) / _MAX_TURN * 1.02         # ≈ 1.19 s

# ── Goal & map constants ─────────────────────────────────────────────────────
GOAL_SET = frozenset({(7, 7), (7, 8), (8, 7), (8, 8)})
MAZE_SZ  = 16

NORTH, EAST, SOUTH, WEST = 0, 1, 2, 3
_DR = {NORTH:  1, EAST:  0, SOUTH: -1, WEST:  0}
_DC = {NORTH:  0, EAST:  1, SOUTH:  0, WEST: -1}
_OPP = {NORTH: SOUTH, SOUTH: NORTH, EAST: WEST, WEST: EAST}

# For each heading, which cardinal directions do left / front / right rays point?
_SENSOR_DIRS = {
    NORTH: (WEST,  NORTH, EAST ),
    EAST:  (NORTH, EAST,  SOUTH),
    SOUTH: (EAST,  SOUTH, WEST ),
    WEST:  (SOUTH, WEST,  NORTH),
}


# ── A* ─────────────────────────────────────────────────────────────────────

def astar(start: tuple, goals: frozenset, walls: frozenset,
          start_dir: int = NORTH, turn_penalty: float = 0.5) -> list:
    """
    Direction-aware A* with turn penalty.

    start_dir:    the robot's current heading — used as the incoming direction
                  at the start cell so the very first move is penalised correctly.
    turn_penalty: extra cost added to g whenever the path changes direction.
                  Keeps 0.5 proportionality by default; prefer long straights
                  over zig-zag routes of the same Manhattan distance.

    State: (row, col, incoming_direction)  — needed so the same cell can be
    reached optimally from different headings without premature pruning.
    """
    def h(r, c):
        return min(abs(r - gr) + abs(c - gc) for gr, gc in goals)

    counter = 0
    # heap entry: (f, tie-break, g, row, col, incoming_dir, path)
    heap    = [(h(*start), counter, 0.0, start[0], start[1], start_dir, [])]
    visited = set()   # (r, c, incoming_dir)

    while heap:
        _, _, g, r, c, inc_dir, path = heapq.heappop(heap)

        state = (r, c, inc_dir)
        if state in visited:
            continue
        visited.add(state)

        if (r, c) in goals:
            return path

        for d in (NORTH, EAST, SOUTH, WEST):
            nr, nc = r + _DR[d], c + _DC[d]
            if not (0 <= nr < MAZE_SZ and 0 <= nc < MAZE_SZ):
                continue
            if (r, c, d) in walls or (nr, nc, _OPP[d]) in walls:
                continue
            if (nr, nc, d) in visited:
                continue
            # Straight ahead costs 1.0; any direction change costs 1.0 + turn_penalty
            ng = g + 1.0 + (0.0 if d == inc_dir else turn_penalty)
            counter += 1
            heapq.heappush(
                heap,
                (ng + h(nr, nc), counter, ng, nr, nc, d, path + [(nr, nc)])
            )

    return []


# ── Solver node ─────────────────────────────────────────────────────────────

class StudentSolver(Node):
    AT_CELL   = 0   # scan walls → plan next move → decide action
    TURNING   = 1   # pivot in place (timed)
    MOVE_FWD  = 2   # driving forward one cell (timed + sensor guard)
    MOVE_WAIT = 3   # coasting to a complete stop before next scan

    def __init__(self):
        super().__init__('student_solver')
        self.scan_sub = self.create_subscription(
            LaserScan, '/mouse/scan', self.scan_callback, 10)
        self.cmd_pub = self.create_publisher(
            Twist, '/mouse/cmd_vel', 10)

        # Dead-reckoned position (cell coordinates)
        # Robot spawns at world (1.5, 1.5) → cell row=1, col=1
        self.row  = 1
        self.col  = 1
        self.face = NORTH   # cardinal heading

        # Online wall map
        self.walls: set = set()

        # State machine
        self.state       = self.AT_CELL
        self.timer       = 0.0
        self.target_face = NORTH

        # Reset detection: track consecutive reactive-fallback triggers.
        # Two rapid map-clears in a row = robot was physically reset (R key).
        self._last_reset_ns = 0
        self._reset_count   = 0

        self.prev_ns = None

        total = TOP_SPEED + ACCELARATION + TURN_SPEED + SENSOR_RANGE
        self.get_logger().info("=== A* Online-Mapping Solver ===")
        self.get_logger().info(
            f"Stats  → SPD:{TOP_SPEED}  ACC:{ACCELARATION}  "
            f"TRN:{TURN_SPEED}  SNS:{SENSOR_RANGE}  (total={total})")
        self.get_logger().info(
            f"Timing → turn_90:{TURN_90_SECS:.2f}s  "
            f"move_fwd:{MOVE_FWD_SECS:.2f}s  move_wait:{MOVE_WAIT_SECS:.2f}s  "
            f"(~{MOVE_FWD_SECS+MOVE_WAIT_SECS:.2f}s/cell)")

    # ── helpers ─────────────────────────────────────────────────────────────

    def _dt(self) -> float:
        now = self.get_clock().now().nanoseconds
        if self.prev_ns is None:
            self.prev_ns = now
        dt = min((now - self.prev_ns) / 1e9, 0.10)
        self.prev_ns = now
        return dt

    def _map_walls(self, sensors: list):
        """Add walls detected by sensors at current cell into the map."""
        for i, d in enumerate(_SENSOR_DIRS[self.face]):
            if sensors[i] < WALL_THRESH:
                self.walls.add((self.row, self.col, d))
                nr, nc = self.row + _DR[d], self.col + _DC[d]
                self.walls.add((nr, nc, _OPP[d]))   # symmetric

    def _advance(self):
        """Move dead-reckoned position one cell in current heading."""
        self.row = max(0, min(MAZE_SZ - 1, self.row + _DR[self.face]))
        self.col = max(0, min(MAZE_SZ - 1, self.col + _DC[self.face]))

    def _next_dir(self, sensors: list):
        """Run A* and return the next cardinal direction, or None if at goal.
        Falls back to live sensor readings if dead-reckoning has corrupted the
        wall map (A* returns no path)."""
        if (self.row, self.col) in GOAL_SET:
            return None

        path = astar((self.row, self.col), GOAL_SET, frozenset(self.walls),
                     start_dir=self.face)

        if path:
            nr, nc = path[0]
            dr, dc = nr - self.row, nc - self.col
            for d in (NORTH, EAST, SOUTH, WEST):
                if _DR[d] == dr and _DC[d] == dc:
                    return d

        # ── Reactive fallback ────────────────────────────────────────────────
        # A* found no path: the dead-reckoned wall map has become corrupted.
        # Check whether this is a rapid second failure — that means the robot
        # was physically reset (R key) and is no longer where we think it is.
        # In that case, also reset our dead-reckoned position to the spawn cell.
        now_ns = self.get_clock().now().nanoseconds
        secs_since_last = (now_ns - self._last_reset_ns) / 1e9
        self._last_reset_ns = now_ns

        if secs_since_last < 10.0:          # two resets within 10 s → R was pressed
            self._reset_count += 1
        else:
            self._reset_count = 1

        if self._reset_count >= 2:
            self.get_logger().warn(
                "Rapid map failures — physical reset detected. "
                "Resetting dead-reckoning to spawn (1,1) NORTH.")
            self.row   = 1
            self.col   = 1
            self.face  = NORTH
            self.state = self.AT_CELL
            self.timer = 0.0
            self._reset_count = 0

        self.get_logger().warn(
            f"A*: no path from ({self.row},{self.col}) — map reset, using sensors")
        self.walls.clear()

        dl, df, dr_s = sensors
        left_d, _, right_d = _SENSOR_DIRS[self.face]
        if dl  > WALL_THRESH: return left_d          # open left  (left-hand rule)
        if df  > WALL_THRESH: return self.face        # open front
        if dr_s > WALL_THRESH: return right_d         # open right
        return _OPP[self.face]                        # dead end — U-turn

    # ── main callback ────────────────────────────────────────────────────────

    def scan_callback(self, msg):
        sensors = list(msg.ranges[:3])   # [d_left, d_front, d_right]
        dt      = self._dt()
        cmd     = Twist()

        # ── AT_CELL: scan → plan → queue next action ──────────────────────
        if self.state == self.AT_CELL:
            self._map_walls(sensors)

            next_d = self._next_dir(sensors)
            if next_d is None:
                # Goal reached or truly stuck — hold still
                self.cmd_pub.publish(cmd)
                return

            turns = (next_d - self.face) % 4   # 0=go, 1=right, 2=U-turn, 3=left
            self.target_face = next_d

            if turns == 0:
                # Already facing the right way — move immediately
                self.state = self.MOVE_FWD
                self.timer = MOVE_FWD_SECS
            else:
                self.state = self.TURNING
                self.timer = TURN_90_SECS if turns != 2 else TURN_90_SECS * 2.0
                cmd.angular.z = _MAX_TURN if turns == 3 else -_MAX_TURN

        # ── TURNING: timed pivot, then start moving ────────────────────────
        elif self.state == self.TURNING:
            self.timer -= dt
            turns = (self.target_face - self.face) % 4
            cmd.linear.x  = 0.0
            cmd.angular.z = _MAX_TURN if turns == 3 else -_MAX_TURN
            if self.timer <= 0:
                self.face      = self.target_face
                self.state     = self.MOVE_FWD
                self.timer     = MOVE_FWD_SECS
                cmd.angular.z  = 0.0   # clear residual turn command on transition

        # ── MOVE_FWD: drive forward for exactly one cell ───────────────────
        elif self.state == self.MOVE_FWD:
            self.timer -= dt
            time_in_move = MOVE_FWD_SECS - self.timer   # elapsed in this state

            if sensors[1] < FRONT_STOP:
                if time_in_move > 0.40:
                    # We've been moving long enough — genuinely reached next cell
                    self._advance()
                    cmd.linear.x = 0.0
                    self.state   = self.MOVE_WAIT
                    self.timer   = MOVE_WAIT_SECS
                else:
                    # Triggered immediately (< 0.40 s): wall A* didn't know about.
                    # Map it from current sensors and replanning without advancing.
                    self._map_walls(sensors)
                    cmd.linear.x = 0.0
                    self.state   = self.AT_CELL

            else:
                cmd.linear.x = FWD_SPEED

                # Lateral heading correction: keep mouse centred in corridor
                dl, dr_s = sensors[0], sensors[2]
                if dl < WALL_THRESH and dr_s < WALL_THRESH:
                    # Walls on both sides — split the error (softened to 0.5)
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

        # ── MOVE_WAIT: coast to zero before scanning again ─────────────────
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
        # ExternalShutdownException fires when the ROS context is shut down
        # from outside (e.g. sim restart). Catch it so we exit cleanly.
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            # Context may already be shut down — that’s fine, just exit.
            pass


if __name__ == '__main__':
    main()
