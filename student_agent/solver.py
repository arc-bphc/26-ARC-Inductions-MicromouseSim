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
TOP_SPEED = 8
ACCELARATION = 7
TURN_SPEED = 5
SENSOR_RANGE = 10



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
        
        self.get_logger().info("Student Solver Node initialized successfully.")
        self.get_logger().info(f"Stats -> Speed: {TOP_SPEED}, Accel: {ACCELARATION}, Turn: {TURN_SPEED}, Range: {SENSOR_RANGE}")

        



   
    def scan_callback(self, msg):

        d_left = msg.ranges[0]
        d_front = msg.ranges[1]
        d_right = msg.ranges[2]

        # initializing
        if not hasattr(self, "walls"):
            self.walls = [[[None, None, None, None] for _ in range(16)] for _ in range(16)]
            self.row = 1
            self.col = 1
            self.direction = 0       # 0=N, 1=E, 2=S, 3=W
            self.state = "sense"
            self.target = None
            self.count = 0

        #sense- checks right lefft and front sensors then notes if there is a wall in that direction
        if self.state == "sense":

            sensors = [d_left, d_front, d_right]
            relative = [3, 0, 1]

            for i in range(3):
                if sensors[i] < 0.72:
                    wall = True
                else:
                    wall = False

                side = (relative[i] + self.direction) % 4
                self.walls[self.row][self.col][side] = wall

                if side == 0 and self.row < 15:
                    self.walls[self.row + 1][self.col][2] = wall
                elif side == 1 and self.col < 15:
                    self.walls[self.row][self.col + 1][3] = wall
                elif side == 2 and self.row > 0:
                    self.walls[self.row - 1][self.col][0] = wall
                elif side == 3 and self.col > 0:
                    self.walls[self.row][self.col - 1][1] = wall

            #tracking info about the current cell and also its neighbouring cell
        
        #flood fill algo
            flood = [[999 for _ in range(16)] for _ in range(16)]
            queue = [(7, 7), (7, 8), (8, 7), (8, 8)]

            for r, c in queue:
                flood[r][c] = 0

            while queue:
                r, c = queue.pop(0)

                for side in range(4):
                    if self.walls[r][c][side] is True:
                        continue

                    nr, nc = r, c

                    if side == 0:
                        nr += 1
                    elif side == 1:
                        nc += 1
                    elif side == 2:
                        nr -= 1
                    else:
                        nc -= 1

                    if 0 <= nr < 16 and 0 <= nc < 16:
                        if flood[nr][nc] == 999:
                            flood[nr][nc] = flood[r][c] + 1
                            queue.append((nr, nc))
                #calculates flood fill distance from every reachable cell to the goal; closer cells get lower value           

            # choosing next cell 
            best = None
            best_value = 999

            choices = [
                self.direction,
                (self.direction + 3) % 4,
                (self.direction + 1) % 4,
                (self.direction + 2) % 4
            ]

            for side in choices:

                if self.walls[self.row][self.col][side] is True:
                    continue

                nr, nc = self.row, self.col

                if side == 0:
                    nr += 1
                elif side == 1:
                    nc += 1
                elif side == 2:
                    nr -= 1
                else:
                    nc -= 1

                if 0 <= nr < 16 and 0 <= nc < 16:
                    if flood[nr][nc] < best_value:
                        best_value = flood[nr][nc]
                        best = side
        
            self.target = best
            self.count = 0

        #cell with lowest flood fill value is chosen; 
        #if tie- straight > left > right > back is the preference order

            #turn decision- decides where to turn right/left/straight/back
            if self.target is not None and self.target != self.direction:

                difference = (self.target - self.direction) % 4

                if difference == 1:
                    self.state = "turn_right"
                elif difference == 3:
                    self.state = "turn_left"
                else:
                    self.state = "turn_back"

            else:
                self.state = "move"

    #right
        if self.state == "turn_right":

            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = -1.5
            self.cmd_pub.publish(cmd)

            self.count += 1

            if self.count >= 42:
                self.direction = (self.direction + 1) % 4
                self.count = 0
                self.state = "sense"

            return         
        #turns 90 degree to right + updates stored direction

        #left
        if self.state == "turn_left":

            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = 1.5
            self.cmd_pub.publish(cmd)

            self.count += 1

            if self.count >= 42:
                self.direction = (self.direction + 3) % 4
                self.count = 0
                self.state = "sense"

            return 
        
            #back
        if self.state == "turn_back":

            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = -1.5
            self.cmd_pub.publish(cmd)

            self.count += 1

            if self.count >= 84:
                self.direction = (self.direction + 2) % 4
                self.count = 0
                self.state = "sense"

            return

        #moving- moves mouse frwd by one cell, updates mouse's position
        if self.state == "move":

            cmd = Twist()
            cmd.linear.x = 0.5
            cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)

            self.count += 1

            if self.count >= 40:
                if self.direction == 0:
                    self.row += 1
                elif self.direction == 1:
                    self.col += 1
                elif self.direction == 2:
                    self.row -= 1
                else:
                    self.col -= 1

                self.count = 0
                self.state = "stop"

            return
            
        #stops mouse briefly, checks if goals has been reached
        if self.state == "stop":

            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)

            self.count += 1

            if self.count >= 7:
                self.count = 0

                if 7 <= self.row <= 8 and 7 <= self.col <= 8:
                    self.state = "done"
                else:
                    self.state = "sense"

            return
        
        # done
        if self.state == "done":

            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)

            return

        

        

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
    #check 

