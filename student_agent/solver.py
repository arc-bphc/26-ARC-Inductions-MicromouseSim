"""
Micromouse solver — sensor mapping + flood-fill path planning.

The bot never free-runs.  It walks the maze one cell at a time, and at every
cell centre it:

    1. reads the three rays to learn which walls this cell has,
    2. re-runs a flood-fill from the goal over everything it currently knows,
    3. steps into the neighbour with the lowest flood value.

Unknown walls are assumed OPEN, so the flood-fill is optimistic: it believes a
shortcut exists until a sensor proves otherwise.  Re-planning after every cell
means a newly discovered wall instantly reroutes the bot.  The maze generator
is a recursive backtracker (a spanning tree), so this is guaranteed to reach
the goal, and it does not get trapped by the loop around the goal pocket the
way a plain wall-follower can.
"""

import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

# ==========================================
# These four parameters MUST add up to exactly 30!
# ==========================================
TOP_SPEED = 6
ACCELARATION = 12
TURN_SPEED = 9
SENSOR_RANGE = 3

# --- engine-side scaling (mirrors validate_and_load_constraints) ------------
MAX_SPEED = TOP_SPEED * 0.2        # cells / s
ACCEL     = ACCELARATION * 0.1     # cells / s^2
MAX_TURN  = TURN_SPEED * 0.15      # rad / s
MAX_RANGE = SENSOR_RANGE * 0.4     # cells

N_CELLS    = 16
GOAL_CELLS = ((7, 7), (7, 8), (8, 7), (8, 8))

# direction indices, clockwise: 0=N 1=E 2=S 3=W
DX        = (0, 1, 0, -1)
DY        = (1, 0, -1, 0)
DIR_ANGLE = (math.pi / 2, 0.0, -math.pi / 2, math.pi)
DIR_NAME  = ("N", "E", "S", "W")

# An adjacent wall sits 0.5 away; an open side returns MAX_RANGE.
WALL_THRESH = min(0.85, 0.9 * MAX_RANGE)


def _wrap(a):
    """Fold an angle into (-pi, pi]."""
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def _clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class StudentSolver(Node):
    def __init__(self):
        super().__init__('student_solver')

        self.scan_sub = self.create_subscription(LaserScan, '/mouse/scan', self.scan_callback, 10)
        self.vel_sub  = self.create_subscription(Twist, '/mouse/vel', self.vel_callback, 10)
        self.cmd_pub  = self.create_publisher(Twist, '/mouse/cmd_vel', 10)

        # --- map: one 4-bit mask per cell, indexed [cy][cx] -----------------
        self.walls = [[0] * N_CELLS for _ in range(N_CELLS)]
        self.known = [[0] * N_CELLS for _ in range(N_CELLS)]
        for i in range(N_CELLS):
            self._mark(i, 0, 2, True)                # south border
            self._mark(i, N_CELLS - 1, 0, True)      # north border
            self._mark(0, i, 3, True)                # west border
            self._mark(N_CELLS - 1, i, 1, True)      # east border

        # --- pose: START_POS (1.5, 1.5) is the centre of cell (1, 1) --------
        self.cx, self.cy = 1, 1
        self.dir     = 0                  # engine starts us facing north
        self.heading = DIR_ANGLE[0]

        # --- runtime --------------------------------------------------------
        self.v_lin  = 0.0
        self.v_ang  = 0.0
        self.state  = 'SCAN'
        self.t_prev = None
        self.settle = 0
        self.target_dir = 0
        self.travelled  = 0.0
        self.stall_t    = 0.0
        self.steps      = 0

        self.get_logger().info(
            "solver up | speed %.2f  accel %.2f  turn %.2f  range %.2f"
            % (MAX_SPEED, ACCEL, MAX_TURN, MAX_RANGE))

    # ----------------------------------------------------------------- map
    def _mark(self, cx, cy, d, present):
        """Record a wall on side `d` of (cx, cy), and its mirror in the neighbour."""
        if not (0 <= cx < N_CELLS and 0 <= cy < N_CELLS):
            return
        bit = 1 << d
        self.known[cy][cx] |= bit
        if present:
            self.walls[cy][cx] |= bit
        else:
            self.walls[cy][cx] &= ~bit

        nx, ny = cx + DX[d], cy + DY[d]
        if 0 <= nx < N_CELLS and 0 <= ny < N_CELLS:
            obit = 1 << ((d + 2) % 4)
            self.known[ny][nx] |= obit
            if present:
                self.walls[ny][nx] |= obit
            else:
                self.walls[ny][nx] &= ~obit

    def _blocked(self, cx, cy, d):
        """Known wall == blocked.  Unknown == optimistically open."""
        return bool(self.walls[cy][cx] & (1 << d))

    # --------------------------------------------------------------- plan
    def _flood(self):
        """Breadth-first distance-to-goal over every edge not known to be a wall."""
        INF = 10 ** 6
        dist = [[INF] * N_CELLS for _ in range(N_CELLS)]
        q = deque()
        for gx, gy in GOAL_CELLS:
            dist[gy][gx] = 0
            q.append((gx, gy))
        while q:
            cx, cy = q.popleft()
            nd = dist[cy][cx] + 1
            for d in range(4):
                if self._blocked(cx, cy, d):
                    continue
                nx, ny = cx + DX[d], cy + DY[d]
                if 0 <= nx < N_CELLS and 0 <= ny < N_CELLS and dist[ny][nx] > nd:
                    dist[ny][nx] = nd
                    q.append((nx, ny))
        return dist

    def _choose(self):
        """Lowest flood value wins; ties prefer straight ahead to save turns."""
        dist = self._flood()
        order = (self.dir, (self.dir - 1) % 4, (self.dir + 1) % 4, (self.dir + 2) % 4)
        best = None
        for pref, d in enumerate(order):
            if self._blocked(self.cx, self.cy, d):
                continue
            nx, ny = self.cx + DX[d], self.cy + DY[d]
            if not (0 <= nx < N_CELLS and 0 <= ny < N_CELLS):
                continue
            key = (dist[ny][nx], pref)
            if best is None or key < best[0]:
                best = (key, d)
        return None if best is None else best[1]

    # --------------------------------------------------------------- loop
    def vel_callback(self, msg):
        self.v_lin = msg.linear.x
        self.v_ang = msg.angular.z

    def scan_callback(self, msg):
        now = time.time()
        dt = 0.05 if self.t_prev is None else _clamp(now - self.t_prev, 0.005, 0.2)
        self.t_prev = now

        # Angular velocity is applied instantly by the engine, so integrating
        # the reported rate tracks true heading very closely.
        self.heading = _wrap(self.heading + self.v_ang * dt)

        d_left  = float(msg.ranges[0])
        d_front = float(msg.ranges[1])
        d_right = float(msg.ranges[2])

        cmd = Twist()
        if self.state == 'SCAN':
            self._do_scan(cmd, d_left, d_front, d_right)
        elif self.state == 'TURN':
            self._do_turn(cmd)
        elif self.state == 'DRIVE':
            self._do_drive(cmd, dt, d_left, d_front, d_right)
        self.cmd_pub.publish(cmd)

    def _do_scan(self, cmd, dl, df, dr):
        # Brake first — the rays only mean "this cell's walls" once we're parked.
        # The upper bound matters: once the engine flags the maze solved it stops
        # stepping the physics, so the reported velocity freezes at its last value
        # and would otherwise hold us here forever.
        if self.settle < 2 or (abs(self.v_lin) > 0.03 and self.settle < 40):
            self.settle += 1
            return

        self.heading = DIR_ANGLE[self.dir]      # re-anchor, we are axis aligned here

        self._mark(self.cx, self.cy, self.dir,            df < WALL_THRESH)
        self._mark(self.cx, self.cy, (self.dir - 1) % 4,  dl < WALL_THRESH)
        self._mark(self.cx, self.cy, (self.dir + 1) % 4,  dr < WALL_THRESH)

        if (self.cx, self.cy) in GOAL_CELLS:
            self.get_logger().info("GOAL REACHED at cell (%d,%d) in %d steps"
                                   % (self.cx, self.cy, self.steps))
            self.state = 'DONE'
            return

        nd = self._choose()
        if nd is None:
            self.get_logger().error("sealed in at (%d,%d)" % (self.cx, self.cy))
            self.state = 'DONE'
            return

        self.steps += 1
        self.settle = 0
        self.get_logger().info("step %3d | cell (%2d,%2d) facing %s -> go %s"
                               % (self.steps, self.cx, self.cy,
                                  DIR_NAME[self.dir], DIR_NAME[nd]))
        if nd == self.dir:
            self.state     = 'DRIVE'
            self.travelled = 0.0
            self.stall_t   = 0.0
        else:
            self.target_dir = nd
            self.state      = 'TURN'

    def _do_turn(self, cmd):
        err = _wrap(DIR_ANGLE[self.target_dir] - self.heading)
        if abs(err) < 0.025:
            self.dir     = self.target_dir
            self.heading = DIR_ANGLE[self.dir]
            self.state   = 'SCAN'
            self.settle  = 0
            return
        w = _clamp(4.0 * err, -MAX_TURN, MAX_TURN)
        if abs(w) < 0.25:                       # don't crawl the last few degrees
            w = 0.25 if w > 0 else -0.25
        cmd.angular.z = w

    def _do_drive(self, cmd, dt, dl, df, dr):
        self.travelled += self.v_lin * dt
        remaining = 1.0 - self.travelled

        # A front wall is a fixed landmark: it closes 1:1 with our motion, so
        # snapping to it cancels accumulated dead-reckoning error.
        if df < MAX_RANGE - 0.02:
            predicted_end = df - remaining
            snapped = round(predicted_end - 0.5) + 0.5
            if abs(snapped - predicted_end) < 0.3:
                remaining = df - snapped

        if df < 0.26:                # overshot the centre — stop before contact
            remaining = 0.0

        if remaining <= 0.03:
            self.cx += DX[self.dir]
            self.cy += DY[self.dir]
            if (self.cx, self.cy) in GOAL_CELLS:
                self.get_logger().info("GOAL REACHED at cell (%d,%d) after %d steps"
                                       % (self.cx, self.cy, self.steps))
                self.state = 'DONE'
                return
            self.state  = 'SCAN'
            self.settle = 0
            return

        # Commanded forward but not moving => we are pressed against something.
        if abs(self.v_lin) < 0.02:
            self.stall_t += dt
        else:
            self.stall_t = 0.0
        if self.stall_t > 1.2:
            if self.travelled > 0.6:            # we probably did cross the boundary
                self.cx += DX[self.dir]
                self.cy += DY[self.dir]
            else:
                self._mark(self.cx, self.cy, self.dir, True)
            self.get_logger().warn("stalled — replanning from (%d,%d)" % (self.cx, self.cy))
            self.state  = 'SCAN'
            self.settle = 0
            return

        # Never carry more speed than we can shed in the distance that's left.
        v = min(MAX_SPEED, math.sqrt(2.0 * ACCEL * 0.75 * max(remaining, 0.0)))
        cmd.linear.x = max(v, 0.12)

        # Cascaded steering: lateral error -> heading setpoint -> turn rate.
        lw, rw = dl < WALL_THRESH, dr < WALL_THRESH
        if lw and rw:
            err = dl - dr
        elif lw:
            err = 2.0 * (dl - 0.5)
        elif rw:
            err = 2.0 * (0.5 - dr)
        else:
            err = 0.0                            # open on both sides, hold heading
        err = _clamp(err, -0.4, 0.4)

        desired = DIR_ANGLE[self.dir] + _clamp(0.9 * err, -0.35, 0.35)
        cmd.angular.z = _clamp(4.0 * _wrap(desired - self.heading),
                               -0.6 * MAX_TURN, 0.6 * MAX_TURN)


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
