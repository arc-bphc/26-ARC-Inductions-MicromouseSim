"""
ARC Micromouse solver — Phase 1 DFS (Phase 2 flood fill behind PLANNER flag).

Layering (kept strictly separate, see spec §4):

    Perception    classify_scan()      raw ranges -> wall/open per absolute dir
    Localization  integrate_pose()     dead reckoning + per-cell re-snap
    Mapping       mark_wall()          persistent absolute-direction wall map
    Planning      plan_dfs/plan_flood  choose the next cell to drive into
    Execution     control_loop()       SETTLE -> SCAN -> TURN -> VERIFY -> MOVE

The mouse stops in every cell, takes a scan at rest, folds it into the map,
decides once, then physically performs one turn followed by one straight
one-cell drive. Slow and verifiable, which is the grading bar.

No pose topic exists (verified: `ros2 topic list` returns only /mouse/cmd_vel,
/mouse/scan, /mouse/vel, /parameter_events, /rosout), so position is
dead-reckoned from the achieved-velocity feedback on /mouse/vel and re-snapped
to the exact cell centre after every completed move. Error therefore never
compounds across more than one cell.
"""

import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

# ---------------------------------------------------------------------------
# THE 30 POINT BUDGET  (must sum to exactly 30 or sim_engine.py raises)
# ---------------------------------------------------------------------------
TOP_SPEED = 8
ACCELARATION = 7        # spelling matches the README / sim_engine.py getattr
TURN_SPEED = 5
SENSOR_RANGE = 10

# ---------------------------------------------------------------------------
# PHYSICS — every formula below was read out of simulator/sim_engine.py
# validate_and_load_constraints() (lines 60-63), not assumed.
# ---------------------------------------------------------------------------
MAX_SPEED = TOP_SPEED * 0.2             # sim_engine.py:60  -> 1.6
ACCEL_RATE = ACCELARATION * 0.1         # sim_engine.py:61  -> 0.7
MAX_TURN_RATE = TURN_SPEED * 0.15       # sim_engine.py:62  -> 0.75
MAX_SENSOR = SENSOR_RANGE * 0.4         # sim_engine.py:63  -> 4.0 (the clamp)

# sim_engine.py:100 is `self.v_angular = self.target_angular` — angular velocity
# has NO acceleration limit, unlike linear (line 95). Turning is therefore a
# deadbeat problem, not a tuning problem: see turn_command().
CONTROL_HZ = 20.0
TICK = 1.0 / CONTROL_HZ

# ---------------------------------------------------------------------------
# GEOMETRY — from simulator/maze_layouts.py (NUM_CELLS, START_POS, GOAL_CELLS)
# ---------------------------------------------------------------------------
NUM_CELLS = 16
CELL = 1.0
GOAL_CELLS = {(7, 7), (7, 8), (8, 7), (8, 8)}
START_CELL = (1, 1)                     # START_POS = (1.5, 1.5) -> cell (1,1)
START_HEADING = math.pi / 2             # sim_engine.py:79, facing north

# ---------------------------------------------------------------------------
# WALL THRESHOLD — derived, not tuned.
#
# _cast_ray() (sim_engine.py:162) is an exact DDA: it returns the true distance
# to the first wall boundary crossed, and walls sit on integer world coords.
# From a mouse at a cell centre (x.5, y.5) facing a cardinal direction the only
# possible readings are therefore:
#       0.5  wall on this cell's own boundary
#       1.5  one open cell, then a wall
#       2.5 / 3.5 ...
#       4.0  MAX_SENSOR clamp, nothing found
# There is no continuum: wall = 0.5, nearest possible open = 1.5. A single
# boundary at 1.0 sits exactly between them and tolerates half a cell of
# localisation error in either direction. A hysteresis band is deliberately NOT
# used — an "ambiguous, don't record" band is what caused genuine 0.5 readings
# to be silently discarded in the previous implementation.
# ---------------------------------------------------------------------------
WALL_THRESHOLD = 1.0

ARRIVE_EPS = 0.03       # metres of remaining travel counted as "arrived"
ANGLE_EPS = 0.02        # rad; reachable because turning is deadbeat, not P-control
STOPPED_LIN = 0.02      # |v_linear| below this counts as at rest
STOPPED_ANG = 0.02      # |v_angular| below this counts as at rest
MOVE_TRIM_CLAMP = 0.2 * MAX_TURN_RATE   # spec §7: trim must not dominate travel

# A settled, centred, cardinally-facing mouse must read a half-integer (see the
# WALL_THRESHOLD derivation). Anything further off than this means localisation
# has drifted and the map is being written from a wrong position.
RESIDUAL_WARN = 0.12



PLANNER = 'DFS'         # 'DFS' (phase 1) or 'FLOOD' (phase 2)

DELTA = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
DIR_ANGLE = {'N': math.pi / 2, 'E': 0.0, 'S': -math.pi / 2, 'W': math.pi}
OPPOSITE = {'N': 'S', 'S': 'N', 'E': 'W', 'W': 'E'}
ROTATE_LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
ROTATE_RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}
DIR_ORDER = ['N', 'E', 'S', 'W']


def in_bounds(cell):
    c, r = cell
    return 0 <= c < NUM_CELLS and 0 <= r < NUM_CELLS


def normalize_angle(a):
    """Fold to (-pi, pi]. Applied on EVERY heading assignment, never just to diffs."""
    return math.atan2(math.sin(a), math.cos(a))


def cell_center(cell):
    return (cell[0] + 0.5, cell[1] + 0.5)



class StudentSolver(Node):

    def __init__(self):
        super().__init__('student_solver')

        self.scan_sub = self.create_subscription(
            LaserScan, '/mouse/scan', self.scan_callback, 10)
        self.vel_sub = self.create_subscription(
            Twist, '/mouse/vel', self.vel_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/mouse/cmd_vel', 10)

        # --- Localization ---
        self.pos_x, self.pos_y = cell_center(START_CELL)
        self.heading = normalize_angle(START_HEADING)
        self.current_cell = START_CELL
        self.facing = 'N'
        self.last_integrate = None

        # --- Velocity feedback ---
        self.v_linear = 0.0
        self.v_angular = 0.0
        self.cmd_angular = 0.0          # last angular rate we commanded
        self.moving_since = None        # wall-clock time we were last NOT at rest

        # --- Mapping ---
        self.walls = {}                 # (col,row,dir) -> True wall / False open
        self.visited = set()
        self.path = []                  # DFS backtracking stack

        # --- Perception ---
        self.last_scan = None
        self.last_scan_time = None

        # --- Execution ---
        self.state = 'SETTLE'
        self.state_entered = time.time()
        self.pending_dir = None
        self.pending_kind = None        # 'forward' | 'backtrack'
        self.target_heading = None
        self.target_cell = None

        # --- Instrumentation ---
        self.moves = 0
        self.histogram = {}
        self.done = False

        self.get_logger().info("Student Solver Node initialized successfully.")
        self.get_logger().info(
            f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELARATION}, "
            f"Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}  |  planner={PLANNER}")
        self.get_logger().info(
            f"Derived physics -> max_speed={MAX_SPEED} accel={ACCEL_RATE} "
            f"max_turn={MAX_TURN_RATE} sensor_clamp={MAX_SENSOR}")

        self.timer = self.create_timer(TICK, self.control_loop)

    # ------------------------------------------------------------------
    # ROS callbacks
    # ------------------------------------------------------------------
    def scan_callback(self, msg):
        self.last_scan = (msg.ranges[0], msg.ranges[1], msg.ranges[2])
        self.last_scan_time = time.time()
        for r in self.last_scan:
            bucket = round(r * 20) / 20.0
            self.histogram[bucket] = self.histogram.get(bucket, 0) + 1

    def vel_callback(self, msg):
        self.v_linear = msg.linear.x
        self.v_angular = msg.angular.z
        if abs(self.v_linear) > STOPPED_LIN or abs(self.v_angular) > STOPPED_ANG:
            self.moving_since = time.time()

    # ------------------------------------------------------------------
    # Localization
    # ------------------------------------------------------------------
    def integrate_pose(self):
        """Dead reckoning in the same order sim_engine.py:104-106 integrates:
        heading first, then translate along the NEW heading."""
        now = time.time()
        if self.last_integrate is None:
            self.last_integrate = now
            return
        dt = now - self.last_integrate
        self.last_integrate = now
        # Heading integrates the COMMANDED rate, not the /mouse/vel feedback.
        # sim_engine.py:100 assigns v_angular = target_angular with no ramp, so
        # the command is applied exactly and instantly — it is ground truth.
        # The feedback topic, by contrast, arrives one tick late, and a one-tick
        # lag at 0.75 rad/s is 0.0375 rad of phantom error per tick: larger than
        # ANGLE_EPS, so the turn controller limit-cycles and never converges.
        # Translation still uses MEASURED v_linear, which is rate-limited
        # (sim_engine.py:95) and therefore genuinely differs from its command.
        self.heading = normalize_angle(self.heading + self.cmd_angular * dt)
        self.pos_x += self.v_linear * math.cos(self.heading) * dt
        self.pos_y += self.v_linear * math.sin(self.heading) * dt

    def snap_pose(self):
        """Reset BOTH position and heading to their exact ideal values. Heading
        matters as much as position: a heading error rotates all subsequent
        translation into the wrong axis."""
        self.pos_x, self.pos_y = cell_center(self.current_cell)
        self.heading = normalize_angle(DIR_ANGLE[self.facing])

    def correct_pose_from_scan(self, ranges):
        """Close the localisation loop against the rangefinders.

        Snapping alone resets our ESTIMATE but cannot move the real mouse, so a
        systematic per-cell overshoot accumulates in the physical robot and is
        invisible to us. The scan fixes that: from a settled mouse every reading
        should be an exact half-integer (see WALL_THRESHOLD), so the deviation
        from the nearest half-integer IS the true offset from the cell centre.
        Feeding it back into the estimate makes the next MOVE drive the extra
        distance and cancels the error instead of banking it.

        Sign convention: a LARGER-than-ideal reading means we are further from
        that wall, i.e. displaced away from it.
        """
        cx, cy = cell_center(self.current_cell)
        ux, uy = DELTA[self.facing]
        lx, ly = DELTA[ROTATE_LEFT[self.facing]]

        def offset(r):
            if r >= MAX_SENSOR - 0.05:      # clamp: no wall found, no information
                return None
            return r - (round(r - 0.5) + 0.5)

        along = 0.0
        e_front = offset(ranges[1])
        if e_front is not None:
            along = -e_front                # too far from front wall => behind centre

        e_left, e_right = offset(ranges[0]), offset(ranges[2])
        if e_left is not None and e_right is not None:
            lateral = (-e_left + e_right) / 2.0
        elif e_left is not None:
            lateral = -e_left
        elif e_right is not None:
            lateral = e_right
        else:
            lateral = 0.0

        self.pos_x = cx + along * ux + lateral * lx
        self.pos_y = cy + along * uy + lateral * ly

    def at_rest(self):
        return (abs(self.v_linear) <= STOPPED_LIN
                and abs(self.v_angular) <= STOPPED_ANG)

    def fresh_scan_at_rest(self):
        """A scan is usable only if it was captured after we entered this state
        AND after the mouse actually stopped moving. A scan taken mid-rotation
        describes a heading we are no longer at."""
        if self.last_scan is None or self.last_scan_time is None:
            return False
        if not self.at_rest():
            return False
        if self.last_scan_time <= self.state_entered:
            return False
        if self.moving_since is not None and self.last_scan_time <= self.moving_since:
            return False
        return True

    # ------------------------------------------------------------------
    # Motion primitives
    # ------------------------------------------------------------------
    def publish(self, linear, angular):
        cmd = Twist()
        cmd.linear.x = float(max(-MAX_SPEED, min(MAX_SPEED, linear)))
        cmd.angular.z = float(max(-MAX_TURN_RATE, min(MAX_TURN_RATE, angular)))
        self.cmd_angular = cmd.angular.z
        self.cmd_pub.publish(cmd)

    def turn_command(self, target):
        """Deadbeat angular command.

        Because sim_engine.py:100 assigns v_angular = target_angular with no
        ramp, the rate we ask for is the rate we instantly get, held until our
        next command one TICK later. So the rate that exactly closes the
        remaining error in one tick is error/TICK, clamped to the hardware
        limit. This self-limits as the error shrinks — no gain to tune, and it
        cannot become the bang-bang oscillator that a saturating P controller
        degenerates into. The 0.8 factor absorbs timer jitter so we approach
        the tolerance band from inside rather than stepping over it.
        """
        error = normalize_angle(target - self.heading)
        return max(-MAX_TURN_RATE, min(MAX_TURN_RATE, 0.8 * error / TICK))

    def remaining_travel(self):
        """SIGNED progress along the axis of travel. Unsigned Euclidean distance
        grows again after an overshoot, which reads as 'further to go' and makes
        the controller accelerate into a runaway."""
        tx, ty = cell_center(self.target_cell)
        if self.facing == 'E':
            return tx - self.pos_x
        if self.facing == 'W':
            return self.pos_x - tx
        if self.facing == 'N':
            return ty - self.pos_y
        return self.pos_y - ty

    # ------------------------------------------------------------------
    # Mapping
    # ------------------------------------------------------------------
    def mark_wall(self, cell, direction, is_wall):
        """A wall is shared by two cells; writing one side must write the other,
        or the two cells can disagree and the map self-contradicts."""
        self.walls[(cell[0], cell[1], direction)] = is_wall
        dc, dr = DELTA[direction]
        nb = (cell[0] + dc, cell[1] + dr)
        if in_bounds(nb):
            self.walls[(nb[0], nb[1], OPPOSITE[direction])] = is_wall

    def classify_scan(self, ranges):
        """ranges[0]=left, [1]=front, [2]=right, RELATIVE to current facing.
        Converted to absolute directions immediately — nothing downstream ever
        stores 'left' or 'right', because a wall does not move when we turn."""
        left_dir = ROTATE_LEFT[self.facing]
        front_dir = self.facing
        right_dir = ROTATE_RIGHT[self.facing]
        return {
            left_dir: ranges[0] < WALL_THRESHOLD,
            front_dir: ranges[1] < WALL_THRESHOLD,
            right_dir: ranges[2] < WALL_THRESHOLD,
        }

    def record_scan(self, ranges):
        for direction, is_wall in self.classify_scan(ranges).items():
            self.mark_wall(self.current_cell, direction, is_wall)

    def check_residuals(self, ranges):
        """Continuous localisation check. From a centred mouse facing a cardinal
        direction every reading must be a half-integer (see WALL_THRESHOLD).
        A drifting residual means we are writing map data from a wrong pose —
        the failure that must be caught immediately, not diagnosed later."""
        worst = 0.0
        for r in ranges:
            if r >= MAX_SENSOR - 0.05:      # sensor clamp, carries no position info
                continue
            worst = max(worst, abs(r - 0.5 - round(r - 0.5)))
        if worst > RESIDUAL_WARN:
            self.get_logger().warn(
                f"LOCALIZATION DRIFT at {self.current_cell} facing {self.facing}: "
                f"residual={worst:.3f} raw={tuple(round(r,3) for r in ranges)} "
                f"pose=({self.pos_x:.3f},{self.pos_y:.3f},{self.heading:.3f})")
        return worst

    def walls_of(self, cell):
        return {d: self.walls.get((cell[0], cell[1], d)) for d in DIR_ORDER}

    def is_open(self, cell, direction):
        """Unknown counts as open — an optimistic assumption that gets corrected
        the moment the cell is actually scanned."""
        return self.walls.get((cell[0], cell[1], direction)) is not True

    # ------------------------------------------------------------------
    # Planning
    # ------------------------------------------------------------------
    def candidates(self):
        out = []
        for d in DIR_ORDER:
            if not self.is_open(self.current_cell, d):
                continue
            dc, dr = DELTA[d]
            nb = (self.current_cell[0] + dc, self.current_cell[1] + dr)
            if not in_bounds(nb) or nb in self.visited:
                continue
            out.append(d)
        return out

    def plan_dfs(self):
        """Returns (direction, kind) or None if the maze is exhausted."""
        cands = self.candidates()
        if cands:
            return (cands[0], 'forward')
        if self.path:
            prev = self.path[-1]
            dc = prev[0] - self.current_cell[0]
            dr = prev[1] - self.current_cell[1]
            for d, delta in DELTA.items():
                if delta == (dc, dr):
                    return (d, 'backtrack')
            self.impossible(f"stack top {prev} is not adjacent to {self.current_cell}")
            return None
        return None

    def flood_distances(self):
        """BFS outward from all four goal cells. Confirmed walls block; unknown
        walls are treated as open. Recomputed from scratch after every new
        discovery, so a dead end's value rises above its neighbours' instead of
        continuing to attract the mouse (the Bug #7 oscillation)."""
        dist = {c: 0 for c in GOAL_CELLS}
        q = deque(GOAL_CELLS)
        while q:
            cur = q.popleft()
            for d in DIR_ORDER:
                if not self.is_open(cur, d):
                    continue
                dc, dr = DELTA[d]
                nb = (cur[0] + dc, cur[1] + dr)
                if in_bounds(nb) and nb not in dist:
                    dist[nb] = dist[cur] + 1
                    q.append(nb)
        return dist

    def plan_flood(self):
        dist = self.flood_distances()
        here = dist.get(self.current_cell)
        if here is None:
            self.impossible(f"goal unreachable from {self.current_cell}")
            return None
        best = None
        for d in DIR_ORDER:
            if not self.is_open(self.current_cell, d):
                continue
            dc, dr = DELTA[d]
            nb = (self.current_cell[0] + dc, self.current_cell[1] + dr)
            if not in_bounds(nb):
                continue
            nd = dist.get(nb)
            # Strictly lower only. Stepping to an equal-or-higher value is what
            # lets the mouse walk A -> B -> A forever.
            if nd is None or nd >= here:
                continue
            straight = (d == self.facing)
            key = (nd, 0 if straight else 1)
            if best is None or key < best[0]:
                best = (key, d)
        if best is None:
            self.impossible(f"no descending neighbour at {self.current_cell} (dist={here})")
            return None
        return (best[1], 'forward')

    # ------------------------------------------------------------------
    # Failure handling — dump and halt. No map reset, no retries, no watchdog.
    # ------------------------------------------------------------------
    def impossible(self, reason):
        self.get_logger().error(f"IMPOSSIBLE CONDITION: {reason}")
        self.get_logger().error(f"pose=({self.pos_x:.3f},{self.pos_y:.3f}) "
                                f"heading={self.heading:.3f} cell={self.current_cell} "
                                f"facing={self.facing}")
        self.get_logger().error(f"visited={len(self.visited)} moves={self.moves} "
                                f"stack_depth={len(self.path)}")
        self.get_logger().error("---- FULL WALL MAP DUMP ----")
        for row in range(NUM_CELLS - 1, -1, -1):
            line = []
            for col in range(NUM_CELLS):
                w = self.walls_of((col, row))
                line.append("".join(
                    d if w[d] is True else ('.' if w[d] is False else '?')
                    for d in DIR_ORDER))
            self.get_logger().error(f"row {row:2d}: " + " ".join(line))
        self.get_logger().error("---- END DUMP ----")
        self.dump_histogram()
        self.state = 'HALT'
        self.done = True

    def dump_histogram(self):
        self.get_logger().info("---- RANGE READING HISTOGRAM ----")
        for bucket in sorted(self.histogram):
            self.get_logger().info(f"  {bucket:5.2f} : {self.histogram[bucket]}")
        self.get_logger().info("---- END HISTOGRAM ----")

    def finish(self):
        elapsed = time.time() - self.state_entered
        self.get_logger().info(
            f"GOAL REACHED at {self.current_cell} — moves={self.moves} "
            f"unique_cells={len(self.visited)}")
        self.dump_histogram()
        self.state = 'DONE'
        self.done = True

    # ------------------------------------------------------------------
    # Execution state machine — exactly one state advances per tick
    # ------------------------------------------------------------------
    def enter(self, state):
        self.state = state
        self.state_entered = time.time()

    def control_loop(self):
        self.integrate_pose()

        if self.state in ('DONE', 'HALT'):
            self.publish(0.0, 0.0)
            return

        handler = getattr(self, f"do_{self.state.lower()}")
        handler()

    def do_settle(self):
        self.publish(0.0, 0.0)
        if self.fresh_scan_at_rest():
            self.enter('SCAN')

    def do_scan(self):
        self.publish(0.0, 0.0)
        ranges = self.last_scan

        first_visit = self.current_cell not in self.visited
        self.visited.add(self.current_cell)
        self.correct_pose_from_scan(ranges)
        self.record_scan(ranges)
        residual = self.check_residuals(ranges)

        w = self.walls_of(self.current_cell)
        self.get_logger().info(
            f"cell={self.current_cell} facing={self.facing} "
            f"walls={{N:{w['N']}, E:{w['E']}, S:{w['S']}, W:{w['W']}}} "
            f"raw=({ranges[0]:.3f},{ranges[1]:.3f},{ranges[2]:.3f}) "
            f"resid={residual:.3f} new={first_visit} "
            f"unique={len(self.visited)} moves={self.moves} stack={len(self.path)}")

        if self.current_cell in GOAL_CELLS:
            self.publish(0.0, 0.0)
            self.finish()
            return

        decision = self.plan_dfs() if PLANNER == 'DFS' else self.plan_flood()
        if decision is None:
            if self.state != 'HALT':
                self.impossible("maze exhausted: no candidates and empty stack")
            return

        self.pending_dir, self.pending_kind = decision
        self.target_heading = normalize_angle(DIR_ANGLE[self.pending_dir])
        self.enter('TURN')

    def do_turn(self):
        error = normalize_angle(self.target_heading - self.heading)
        if abs(error) < ANGLE_EPS:
            self.publish(0.0, 0.0)
            self.facing = self.pending_dir
            self.heading = normalize_angle(self.target_heading)
            self.enter('VERIFY')
            return
        self.publish(0.0, self.turn_command(self.target_heading))

    def do_verify(self):
        """The scan only ever measured left/front/right of the PREVIOUS heading,
        so the direction we just turned to may never have been measured. Take a
        fresh reading before committing to drive into it."""
        self.publish(0.0, 0.0)
        if not self.fresh_scan_at_rest():
            return
        ranges = self.last_scan
        self.record_scan(ranges)
        self.check_residuals(ranges)

        if ranges[1] < WALL_THRESHOLD:
            self.get_logger().warn(
                f"VERIFY blocked: wall {self.pending_dir} of {self.current_cell} "
                f"(front={ranges[1]:.3f}) — replanning")
            self.enter('SCAN')
            return

        # Commit the stack change only now, once the move is actually happening.
        if self.pending_kind == 'forward':
            self.path.append(self.current_cell)
        else:
            self.path.pop()

        dc, dr = DELTA[self.pending_dir]
        self.target_cell = (self.current_cell[0] + dc, self.current_cell[1] + dr)
        self.enter('MOVE')

    def do_move(self):
        remaining = self.remaining_travel()

        # Predictive stop. Linear velocity IS acceleration-limited
        # (sim_engine.py:95), so commanding zero does not stop the mouse — it
        # coasts down at ACCEL_RATE and travels v^2/(2a) more. Braking must
        # therefore begin one stopping-distance short of the target, otherwise
        # every cell overshoots by a fixed amount and the error compounds.
        stop_dist = (self.v_linear ** 2) / (2 * ACCEL_RATE)
        if remaining <= stop_dist + abs(self.v_linear) * TICK + ARRIVE_EPS:
            self.publish(0.0, 0.0)
            if not self.at_rest():
                return                      # brake fully before trusting the pose
            self.current_cell = self.target_cell
            self.moves += 1
            # The direction we arrived from is known-good free information.
            self.mark_wall(self.current_cell, OPPOSITE[self.facing], False)
            self.snap_pose()
            self.enter('SETTLE')
            return

        # Brake to a stop exactly on the cell centre: v = sqrt(2*a*d).
        speed = min(MAX_SPEED, math.sqrt(max(0.0, 2 * ACCEL_RATE * remaining)))
        trim = self.turn_command(DIR_ANGLE[self.facing])
        trim = max(-MOVE_TRIM_CLAMP, min(MOVE_TRIM_CLAMP, trim))
        self.publish(speed, trim)


def main(args=None):
    rclpy.init(args=args)
    node = StudentSolver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
