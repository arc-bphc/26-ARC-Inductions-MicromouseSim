import math
import random

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

# ==========================================
# These four parameters MUST add up to exactly 30!
# ==========================================
TOP_SPEED = 7
ACCELARATION = 7
TURN_SPEED = 8
SENSOR_RANGE = 8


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

        # --- maneuver lock state (prevents stutter-stepping) ---
        self.locked_ticks = 0
        self.current_action = 'NONE'

        # --- stuck detector state ---
        self.stuck_window = []      # recent linear.x commands
        self.stuck_window_size = 60  # ~3 sec at 20Hz
        self.escape_ticks = 0
        self.escape_direction = 1.0

        # --- rotation-based circling detector ---
        self.rot_window = []
        self.rot_window_size = 200          # ~10 sec at 20Hz
        self.rot_trigger = 3 * 2 * math.pi  # 3 full rotations' worth in that window
        self.breakout_ticks = 0
        self.breakout_duration = 50         # ~2.5 sec forced straight dash

        # --- concave-corner trap detector ---
        self.corner_trap_count = 0
        self.cruise_streak = 0
        self.trap_threshold = 3       # this many quick re-triggers = trapped
        self.trap_backup_ticks = 25   # longer backup once trapped

        self.get_logger().info("Student Solver Node initialized successfully.")
        self.get_logger().info(
            f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELARATION}, "
            f"Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}"
        )

    def scan_callback(self, msg):
        cmd = Twist()
        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]

        # --- DIAGNOSTIC LOGGING (throttle to every ~1s = 20 ticks) ---
        if not hasattr(self, '_tick'):
            self._tick = 0
        self._tick += 1
        if self._tick % 20 == 0:
            self.get_logger().info(
                f"[tick {self._tick}] L={d_left:.2f} F={d_front:.2f} R={d_right:.2f} "
                f"action={self.current_action} locked={self.locked_ticks} "
                f"escape={self.escape_ticks}"
            )

        lin = 0.0
        ang = 0.0

        # === 0. IMMEDIATE BUMPER DANGER (absolute top priority) ===
        if d_front < 0.35 or d_left < 0.3 or d_right < 0.3:
            self.current_action = 'BACKUP'
            self.locked_ticks = 10
            self.locked_turn_dir = -1.0 if d_left < d_right else 1.0
            lin = -0.3
            ang = self.locked_turn_dir * 2.0

        # === 1. FORCED ESCAPE MANEUVER ===
        elif self.escape_ticks > 0:
            self.escape_ticks -= 1
            lin = -0.35
            ang = 2.2 * self.escape_direction

        # === 2. CONTINUE AN IN-PROGRESS LOCKED MANEUVER ===
        elif self.locked_ticks > 0:
            self.locked_ticks -= 1
            if self.current_action == 'BACKUP':
                lin = -0.3
                ang = self.locked_turn_dir * 2.0
            elif self.current_action == 'SPIN':
                lin = 0.0
                ang = self.locked_turn_dir * 2.0

        # === 3. FORCED BREAKOUT ===
        elif self.breakout_ticks > 0:
            self.breakout_ticks -= 1
            lin = 0.5
            ang = 0.0

        # === 4. CORNER TURN (front blocked, not yet touching) ===
        elif d_front < 0.7:
            if self.cruise_streak < 15:
                self.corner_trap_count += 1
            else:
                self.corner_trap_count = 0
            self.cruise_streak = 0

            turn_dir = -1.0 if d_right >= d_left else 1.0

            if self.corner_trap_count >= self.trap_threshold:
                self.current_action = 'BACKUP'
                self.locked_ticks = self.trap_backup_ticks
                self.locked_turn_dir = turn_dir
                lin = -0.3
                ang = turn_dir * 2.0
                self.corner_trap_count = 0
            else:
                self.current_action = 'SPIN'
                self.locked_ticks = 8
                self.locked_turn_dir = turn_dir
                lin = 0.0
                ang = turn_dir * 2.0

        # === 5. CRUISING & RIGHT-WALL TRACKING ===
        else:
            self.current_action = 'NONE'
            self.cruise_streak += 1
            lin = 0.5
            if d_right < 0.45:
                ang = 1.2
            elif d_left < 0.45:
                ang = -1.2
            elif d_right <= 1.5:
                error = 0.5 - d_right
                ang = max(-1.0, min(1.0, error * 2.0))
            else:
                ang = 0.0

        cmd.linear.x = lin
        cmd.angular.z = ang
        self.cmd_pub.publish(cmd)
        self._update_progress_tracker(lin, ang)

    def _update_progress_tracker(self, linear_x, angular_z):
        dt = 1.0 / 20.0

        # --- forward-stuck detector ---
        self.stuck_window.append(linear_x)
        if len(self.stuck_window) > self.stuck_window_size:
            self.stuck_window.pop(0)
        if len(self.stuck_window) == self.stuck_window_size:
            avg_forward = sum(self.stuck_window) / len(self.stuck_window)
            if avg_forward < 0.05 and self.escape_ticks == 0:
                self.escape_ticks = 20
                self.escape_direction = random.choice([-1.0, 1.0])
                self.stuck_window = []

        # --- circling detector ---
        self.rot_window.append(abs(angular_z) * dt)
        if len(self.rot_window) > self.rot_window_size:
            self.rot_window.pop(0)
        if len(self.rot_window) == self.rot_window_size:
            total_rotation = sum(self.rot_window)
            if total_rotation > self.rot_trigger and self.breakout_ticks == 0 and self.escape_ticks == 0:
                self.breakout_ticks = self.breakout_duration
                self.locked_ticks = 0
                self.rot_window = []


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