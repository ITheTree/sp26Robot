import pygame
import math
from enum import Enum
import random
# Initialize Pygame
pygame.init()

# Constants
WINDOW_WIDTH = 1280
WINDOW_HEIGHT = 720
FPS = 60
BLUE = (50, 150, 255)
RED = (255, 50, 50)
BLACK = (0, 0, 0)
WHITE = (255, 255, 255)
GREEN = (0, 200, 0)
YELLOW = (255, 255, 0)
THRESHOLD_MULT = 3
class Robot:
    """Robot class that can rotate and move forward"""
    
    def __init__(self, x, y, size=20, speed=5):
        self.x = x
        self.y = y
        self.size = size
        self.speed = speed
        self.angle = 0  # Angle in degrees (0 = pointing right, 90 = pointing down)
        self.is_moving = False
        
    def rotate_left(self, degrees):
        """Rotate counter-clockwise"""
        self.angle -= degrees
        self.angle %= 360
        
    def rotate_right(self, degrees):
        """Rotate clockwise"""
        self.angle += degrees
        self.angle %= 360
        
    def move_forward(self):
        """Move forward in the direction the robot is facing"""
        # Convert angle to radians
        MOVE_SPEED = 0.15
        rad = math.radians(self.angle)
        # Update position
        self.x += MOVE_SPEED * (self.speed * math.cos(rad))
        self.y += MOVE_SPEED * (self.speed * math.sin(rad))
        self.is_moving = True
        
    def stop_moving(self):
        """Stop the robot from moving"""
        self.is_moving = False
        
    def draw(self, surface):
        """Draw the robot as a triangle pointing in the direction it's facing"""
        # Create robot body (circle)
        pygame.draw.circle(surface, BLUE, (int(self.x), int(self.y)), self.size)
        
        # Create direction indicator (triangle pointing forward)
        rad = math.radians(self.angle)
        front_x = self.x + self.size * 1.5 * math.cos(rad)
        front_y = self.y + self.size * 1.5 * math.sin(rad)
        
        # Create direction line
        pygame.draw.line(surface, WHITE, (int(self.x), int(self.y)), 
                        (int(front_x), int(front_y)), 3)
        
        # Draw direction indicator dot
        pygame.draw.circle(surface, GREEN, (int(front_x), int(front_y)), 4)
        
    def get_bounds(self):
        """Get bounding circle for collision detection"""
        return {
            'x': self.x,
            'y': self.y,
            'radius': self.size
        }

class Ball:
    """Projectile ball emitted by LiDAR that travels until collision"""
    def __init__(self, x, y, angle, max_range):
        self.x = x
        self.y = y
        self.start_x = x
        self.start_y = y
        self.angle = angle
        self.max_range = max_range
        self.active = True
        
    def get_distance_traveled(self):
        """Calculate distance from start position"""
        return math.sqrt((self.x - self.start_x)**2 + (self.y - self.start_y)**2)
    
    def draw(self, surface):
        """Draw the ball"""
        if self.active:
            pygame.draw.circle(surface, YELLOW, (int(self.x), int(self.y)), 3)

class Lidar:
    """LiDAR sensor that emits balls in all directions to scan the environment"""
    def __init__(self, robot, max_range=2000, angle_step=2):
        """
        Args:
            robot: Reference to the Robot object
            max_range: Maximum detection range
            angle_step: Degrees between each ball emission
        """
        self.robot = robot
        self.max_range = max_range
        self.angle_step = angle_step
        
        # Current scan state
        self.angle = 0  # Current angle being scanned
        self.distance = max_range  # Distance to most recent ball

        # Record the robot heading at the start of a sweep so we can prefer forward paths
        self.start_heading = self.robot.angle % 360
        
        # Sweep data recording
        self.sweep_data = []  # List of (angle, distance) tuples
        self.sweep_complete = False
        self.sweep_in_progress = False
        self.current_sweep_angle = 0
        
        # Active balls
        self.active_balls = []  # List of Ball objects
        
        # Path width data
        self.largest_path_width = 0
        self.largest_path_indices = (0, 1)
        self.largest_path_heading = 0
    
    def start_sweep(self, obstacles):
        """Start a new sweep by emitting balls at all angles"""
        if not self.sweep_in_progress:
            self.sweep_in_progress = True
            self.current_sweep_angle = 0
            self.sweep_data = []
            self.active_balls = []
            self._obstacles = obstacles
            # Capture the robot heading at the moment the sweep begins
            self.start_heading = self.robot.angle % 360
            # Emit first ball
            self.emit_ball()
    
    def emit_ball(self):
        """Emit a ball at the current sweep angle"""
        if self.current_sweep_angle < 360:
            ball = Ball(self.robot.x, self.robot.y, self.current_sweep_angle, self.max_range)
            # Calculate where ball ends (at collision point)
            lidar_mock = type('obj', (object,), {'angle': self.current_sweep_angle, 'max_range': self.max_range})()
            distance = CollisionDetector.calculate_lidar_distance(self.robot, lidar_mock, self._obstacles)
            ball.x = self.robot.x + distance * math.cos(math.radians(self.current_sweep_angle))
            ball.y = self.robot.y + distance * math.sin(math.radians(self.current_sweep_angle))
            self.active_balls.append(ball)
            self.sweep_data.append((self.current_sweep_angle, distance))
            
            # Update current angle and distance for display
            self.angle = self.current_sweep_angle
            self.distance = distance
            
            self.current_sweep_angle += self.angle_step
        else:
            # Sweep complete
            self.sweep_in_progress = False
            self.sweep_complete = True
            self.calculate_largest_path()
    
    def update(self):
        """Update sweep - emit next ball if sweep is in progress"""
        if self.sweep_in_progress:
            self.emit_ball()
    
    def is_point_in_bounds(self, x, y):
        """Check if a point is within the window boundaries"""
        return 0 <= x <= WINDOW_WIDTH and 0 <= y <= WINDOW_HEIGHT
    
    def calculate_largest_path(self):
        """Calculate the largest path using width/distance score on adjacent points"""
        if len(self.sweep_data) < 2:
            return
        
        max_score = 0
        max_indices = (0, 1)
        
        # Helper function to check if an angle is within forward half (within 90 degrees of start heading)
        def is_forward_facing(angle):
            angle = angle % 360
            start = self.start_heading % 360
            diff = (angle - start) % 360
            if diff > 180:
                diff = 360 - diff
            return diff <= 90
        
        # Check adjacent pairs
        for i in range(len(self.sweep_data) - 1):
            angle1, dist1 = self.sweep_data[i]
            angle2, dist2 = self.sweep_data[i + 1]

            # Only consider paths that are generally forward-facing
            if not (is_forward_facing(angle1) or is_forward_facing(angle2)):
                continue
            
            # Check if both points are in bounds
            rad1 = math.radians(angle1)
            rad2 = math.radians(angle2)
            point1_x = self.robot.x + dist1 * math.cos(rad1)
            point1_y = self.robot.y + dist1 * math.sin(rad1)
            point2_x = self.robot.x + dist2 * math.cos(rad2)
            point2_y = self.robot.y + dist2 * math.sin(rad2)
            
            if not (self.is_point_in_bounds(point1_x, point1_y) and self.is_point_in_bounds(point2_x, point2_y)):
                continue

            # Calculate distance between two points using law of cosines (path width)
            width = lawOfCosines(angle1, angle2, dist1, dist2, root=True)
            
            # Calculate center point of path
            center_x = (point1_x + point2_x) / 2.0
            center_y = (point1_y + point2_y) / 2.0
            
            # Calculate distance from robot to center point
            distance_to_center = math.sqrt((center_x - self.robot.x)**2 + (center_y - self.robot.y)**2)
            
            # Avoid division by zero
            if distance_to_center < 1:
                continue
            
            # Calculate score as width / distance
            score = width / distance_to_center
            
            if score > max_score:
                max_score = score
                max_indices = (i, i + 1)

        # Also check wraparound pair (last, first) to catch wide gaps crossing 359->0 degrees
        angle1, dist1 = self.sweep_data[-1]
        angle2, dist2 = self.sweep_data[0]
        # Only consider wraparound if at least one endpoint is forward-facing
        if is_forward_facing(angle1) or is_forward_facing(angle2):
            # Check if both points are in bounds
            rad1 = math.radians(angle1)
            rad2 = math.radians(angle2)
            point1_x = self.robot.x + dist1 * math.cos(rad1)
            point1_y = self.robot.y + dist1 * math.sin(rad1)
            point2_x = self.robot.x + dist2 * math.cos(rad2)
            point2_y = self.robot.y + dist2 * math.sin(rad2)
            
            if self.is_point_in_bounds(point1_x, point1_y) and self.is_point_in_bounds(point2_x, point2_y):
                width = lawOfCosines(angle1, angle2, dist1, dist2)
                
                # Calculate center point of path
                center_x = (point1_x + point2_x) / 2.0
                center_y = (point1_y + point2_y) / 2.0
                
                # Calculate distance from robot to center point
                distance_to_center = math.sqrt((center_x - self.robot.x)**2 + (center_y - self.robot.y)**2)
                
                # Avoid division by zero
                if distance_to_center >= 1:
                    # Calculate score as width / distance
                    score = width / distance_to_center
                    
                    if score > max_score:
                        max_score = score
                        max_indices = (len(self.sweep_data) - 1, 0)
        
        self.largest_path_width = max_score
        self.largest_path_indices = max_indices
        
        # Calculate middle angle for heading
        if len(self.sweep_data) >= 2:
            angle1, _ = self.sweep_data[max_indices[0]]
            angle2, _ = self.sweep_data[max_indices[1]]
            
            # Calculate middle angle, accounting for wraparound
            diff = (angle2 - angle1) % 360
            self.largest_path_heading = (angle1 + diff / 2) % 360
    
    def filter_path_by_direction(self, goal_direction=None, max_angle_offset=90):
        """
        Filter if the current largest path heading is within max_angle_offset degrees
        of the provided goal_direction. If goal_direction is None, the LiDAR's
        `start_heading` (heading when sweep began) is used. Returns True if path
        is acceptable (i.e., in the front half), False if it's behind.
        """
        if goal_direction is None:
            goal_direction = getattr(self, 'start_heading', self.robot.angle) % 360

        # Calculate angular difference from goal direction (shortest direction)
        diff = (self.largest_path_heading - goal_direction) % 360
        if diff > 180:
            diff = 360 - diff

        return diff <= max_angle_offset
    
    def draw(self, surface):
        """Draw all active balls"""
        for ball in self.active_balls:
            ball.draw(surface)
    
    def draw_largest_path(self, surface):
        """Draw the largest path detected from the sweep"""
        if len(self.sweep_data) < 2:
            return
        
        i1, i2 = self.largest_path_indices
        if i1 >= len(self.sweep_data) or i2 >= len(self.sweep_data):
            return
        
        angle1, dist1 = self.sweep_data[i1]
        angle2, dist2 = self.sweep_data[i2]
        
        # Calculate world coordinates for the two points
        rad1 = math.radians(angle1)
        rad2 = math.radians(angle2)
        
        point1_x = self.robot.x + dist1 * math.cos(rad1)
        point1_y = self.robot.y + dist1 * math.sin(rad1)
        point2_x = self.robot.x + dist2 * math.cos(rad2)
        point2_y = self.robot.y + dist2 * math.sin(rad2)
        
        # Draw line between the two points in the largest path
        pygame.draw.line(surface, (0, 255, 0), 
                        (int(point1_x), int(point1_y)), 
                        (int(point2_x), int(point2_y)), 3)
        
        # Draw points
        pygame.draw.circle(surface, (0, 255, 0), (int(point1_x), int(point1_y)), 4)
        pygame.draw.circle(surface, (0, 255, 0), (int(point2_x), int(point2_y)), 4)

class Obstacle:
    """Rectangular obstacle for collision detection"""
    
    def __init__(self, x, y, width, height):
        self.x = x
        self.y = y
        self.width = width
        self.height = height
        
    def draw(self, surface):
        """Draw the obstacle"""
        rect = pygame.Rect(self.x, self.y, self.width, self.height)
        pygame.draw.rect(surface, RED, rect)
        pygame.draw.rect(surface, YELLOW, rect, 2)  # Border
        
    def get_rect(self):
        """Get rectangle for collision detection"""
        return pygame.Rect(self.x, self.y, self.width, self.height)


class LineObstacle:
    """Line obstacle for collision detection"""
    
    def __init__(self, x1, y1, x2, y2, thickness=8):
        self.x1 = x1
        self.y1 = y1
        self.x2 = x2
        self.y2 = y2
        self.thickness = thickness
        
    def draw(self, surface):
        """Draw the line obstacle"""
        pygame.draw.line(surface, RED, (self.x1, self.y1), (self.x2, self.y2), self.thickness)
        
    def get_line_segment(self):
        """Return the line segment endpoints"""
        return ((self.x1, self.y1), (self.x2, self.y2), self.thickness)


class CollisionDetector:
    """Handle collision detection between robot and obstacles"""
    
    @staticmethod
    def circle_rect_collision(robot, obstacle):
        """
        Detect collision between robot (circle) and obstacle (rect)
        Returns True if collision detected
        """
        robot_bounds = robot.get_bounds()
        obs_rect = obstacle.get_rect()
        
        # Find closest point on rectangle to circle center
        closest_x = max(obs_rect.left, min(robot_bounds['x'], obs_rect.right))
        closest_y = max(obs_rect.top, min(robot_bounds['y'], obs_rect.bottom))
        
        # Calculate distance
        distance = math.sqrt(
            (robot_bounds['x'] - closest_x) ** 2 + 
            (robot_bounds['y'] - closest_y) ** 2
        )
        
        return distance < robot_bounds['radius']
    
    @staticmethod
    def circle_line_collision(robot, line_obstacle):
        """
        Detect collision between robot (circle) and line obstacle
        Returns True if collision detected
        """
        robot_bounds = robot.get_bounds()
        (x1, y1), (x2, y2), thickness = line_obstacle.get_line_segment()
        
        # Calculate distance from point to line segment
        # Vector from line start to end
        dx = x2 - x1
        dy = y2 - y1
        
        # If this is a point, distance is simple
        if dx == 0 and dy == 0:
            dist = math.sqrt((robot_bounds['x'] - x1)**2 + (robot_bounds['y'] - y1)**2)
            return dist < robot_bounds['radius'] + thickness / 2
        
        # Parameter t of closest point on line segment
        t = max(0, min(1, ((robot_bounds['x'] - x1) * dx + (robot_bounds['y'] - y1) * dy) / (dx*dx + dy*dy)))
        
        # Closest point on line segment
        closest_x = x1 + t * dx
        closest_y = y1 + t * dy
        
        # Distance from robot to closest point
        distance = math.sqrt(
            (robot_bounds['x'] - closest_x) ** 2 + 
            (robot_bounds['y'] - closest_y) ** 2
        )
        
        return distance < robot_bounds['radius'] + thickness / 2
    
    @staticmethod
    def ray_line_collision(ray_x, ray_y, ray_angle, line_obstacle, max_range):
        """
        Calculate distance from ray origin to line obstacle intersection
        Returns distance to collision, or max_range if no collision
        """
        (x1, y1), (x2, y2), thickness = line_obstacle.get_line_segment()
        
        # Ray direction
        rad = math.radians(ray_angle)
        ray_dx = math.cos(rad)
        ray_dy = math.sin(rad)
        
        # Line segment vector
        line_dx = x2 - x1
        line_dy = y2 - y1
        
        # Calculate intersection using ray-line formula
        denom = ray_dx * (-line_dy) - ray_dy * (-line_dx)
        
        if abs(denom) < 1e-6:  # Ray is parallel to line
            return max_range
        
        t = ((x1 - ray_x) * (-line_dy) - (y1 - ray_y) * (-line_dx)) / denom
        s = (ray_dx * (y1 - ray_y) - ray_dy * (x1 - ray_x)) / denom
        
        # Check if intersection is valid (within ray and line segment)
        if t >= 0 and 0 <= s <= 1:
            distance = t
            # Account for line thickness
            if distance > thickness / 2:
                return distance - thickness / 2
            else:
                return 0
        
        return max_range
    
    @staticmethod
    def calculate_lidar_distance(robot, lidar, obstacles):
        """
        Calculate distance from LiDAR sensor to nearest obstacle
        Returns the distance value
        """
        ray_angle = lidar.angle
        min_distance = lidar.max_range
        
        rad = math.radians(ray_angle)
        ray_dx = math.cos(rad)
        ray_dy = math.sin(rad)
        
        # Check obstacle collisions
        for obstacle in obstacles:
            if isinstance(obstacle, LineObstacle):
                dist = CollisionDetector.ray_line_collision(
                    robot.x, robot.y, ray_angle, obstacle, lidar.max_range
                )
                min_distance = min(min_distance, dist)
        
        return min_distance
def lawOfCosines(angle1, angle2, dist1, dist2, root=True):
    """
    Calculate distance between two points given polar coordinates (angles in degrees and distances).
    Uses the law of cosines: c^2 = a^2 + b^2 - 2ab*cos(theta).
    By default returns the linear distance (sqrt of c^2). If root=False, returns c^2.
    """
    # Convert angle difference to radians for math.cos
    theta_rad = math.radians((angle1 - angle2) % 360)
    # Law of cosines
    c2 = dist1 ** 2 + dist2 ** 2 - 2 * dist1 * dist2 * math.cos(theta_rad)
    # Guard against small negative values due to floating point
    if c2 < 0 and c2 > -1e-9:
        c2 = 0.0
    if root:
        return math.sqrt(c2)
    return c2


class AutomationController:
    """Automated control system that follows the arrow instructions"""
    
    def __init__(self, simulation_manager):
        self.sim = simulation_manager
        self.robot = simulation_manager.robot
        self.turn_speed = 3  # Degrees per frame
        self.enabled = True
        
    def update(self):
        """Update automation logic each frame based on arrow indicators"""
        if not self.enabled:
            return
        
        # Both obstacles close - continue straight
        if self.sim.obstacle_left and self.sim.obstacle_right:
            self.robot.move_forward()
        # Obstacle on left - turn right and move forward
        elif self.sim.obstacle_left:
            self.robot.rotate_right(self.turn_speed)
            self.robot.move_forward()
        # Obstacle on right - turn left and move forward
        elif self.sim.obstacle_right:
            self.robot.rotate_left(self.turn_speed)
            self.robot.move_forward()
        # No obstacles - follow the largest path heading
        else:
            # If there's an explicit path target (midpoint), navigate toward it
            if self.sim.path_target is not None:
                tx, ty = self.sim.path_target
                dx = tx - self.robot.x
                dy = ty - self.robot.y
                distance = math.hypot(dx, dy)
                target_angle = math.degrees(math.atan2(dy, dx)) % 360

                self.turn_toward_angle(target_angle)

                # Move while not within threshold; stop and clear target when reached
                if distance > self.sim.path_follow_threshold:
                    self.robot.move_forward()
                else:
                    self.robot.stop_moving()
                    self.sim.path_target = None
                    self.sim.following_path = False
            else:
                # Fall back to heading-based navigation
                self.turn_toward_angle(self.sim.largest_path_heading)
                self.robot.move_forward()
    
    def turn_toward_angle(self, target_angle):
        """Gradually rotate robot toward target angle using shortest path"""
        # Normalize angles to 0-360
        current = self.robot.angle % 360
        target = target_angle % 360
        
        # Calculate shortest rotation direction
        diff = (target - current) % 360
        
        # If more than 180 degrees, rotate the other way
        if diff > 180:
            self.robot.rotate_left(self.turn_speed)
        elif diff > self.turn_speed:
            self.robot.rotate_right(self.turn_speed)
        # If diff is small (< turn_speed), we're close enough


class SimulationManager:
    """Manages the main simulation loop"""
    
    def __init__(self):
        self.screen = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
        pygame.display.set_caption("Robot Simulation - Use arrow keys to move/rotate")
        self.clock = pygame.time.Clock()
        self.running = True
        
        # Create robot and obstacles
        self.robot = Robot(50, WINDOW_HEIGHT // 2, size=15, speed=4)
        
        # Create line obstacles matching the image
        self.obstacles = [
            LineObstacle(0, 50, WINDOW_WIDTH, 50, thickness=8),  # Top horizontal line
            LineObstacle(0, WINDOW_HEIGHT - 50, WINDOW_WIDTH, WINDOW_HEIGHT - 50, thickness=8),  # Bottom horizontal line
            LineObstacle(100, WINDOW_HEIGHT - 150, 550, WINDOW_HEIGHT - 550, thickness=8),  # Diagonal line
            LineObstacle(WINDOW_WIDTH - 50, 100, WINDOW_WIDTH - 50, WINDOW_HEIGHT - 100, thickness=8),  # Vertical line on right
        ]
        
        # Create single rotating LiDAR sensor
        self.lidar = Lidar(self.robot, max_range=2000, angle_step=2)
        
        # Start the first sweep
        self.lidar.start_sweep(self.obstacles)
        
        self.collision_active = False
        self.show_largest_path = True
        
        # Persistent path data
        self.largest_path_width = 0
        self.largest_path_points = []
        self.largest_path_heading = self.robot.angle  # Default to robot's initial heading
        self.goal_direction = 0  # 0 degrees = heading right (east)
        
        # Side obstacle detection
        self.obstacle_left = False  # Obstacle 15 degrees to the left
        self.obstacle_right = False  # Obstacle 15 degrees to the right
        self.side_obstacle_threshold = self.robot.size * THRESHOLD_MULT  # Double the robot radius
        
        # Create automation controller
        self.automation = AutomationController(self)
        self.automation_enabled = True
        # Path target to navigate to (midpoint of largest path)
        self.path_target = None  # (x, y) or None
        self.path_follow_threshold = self.robot.size * 1.2
        self.following_path = False
        
    def handle_input(self):
        """Handle keyboard input"""
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self.running = False
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    self.running = False
                if event.key == pygame.K_SPACE:
                    self.automation_enabled = not self.automation_enabled
                    self.automation.enabled = self.automation_enabled
        
        # If automation is disabled, allow manual control
        if not self.automation_enabled:
            # Continuous key press handling
            keys = pygame.key.get_pressed()
            
            if keys[pygame.K_UP]:
                self.robot.move_forward()
            else:
                self.robot.is_moving = False
                
            if keys[pygame.K_LEFT]:
                self.robot.rotate_left(3)
                
            if keys[pygame.K_RIGHT]:
                self.robot.rotate_right(3)
                
            # Alternative controls (WASD)
            if keys[pygame.K_w]:
                self.robot.move_forward()
                
            if keys[pygame.K_a]:
                self.robot.rotate_left(3)
                
            if keys[pygame.K_d]:
                self.robot.rotate_right(3)
    
    def update(self):
        """Update simulation state"""
        # Update LiDAR - emit balls
        self.lidar.update()
        
        # Update persistent path data when sweep completes
        if self.lidar.sweep_complete:
            self.largest_path_width = self.lidar.largest_path_width
            
            # Only update heading if path is pointing generally forward relative to
            # the robot heading at the start of the LiDAR sweep (front half).
            if self.lidar.filter_path_by_direction(max_angle_offset=90):
                self.largest_path_heading = self.lidar.largest_path_heading
            
            # Calculate the world coordinates for the largest path
            if len(self.lidar.sweep_data) > 0:
                i1, i2 = self.lidar.largest_path_indices
                if i1 < len(self.lidar.sweep_data) and i2 < len(self.lidar.sweep_data):
                    angle1, dist1 = self.lidar.sweep_data[i1]
                    angle2, dist2 = self.lidar.sweep_data[i2]
                    
                    rad1 = math.radians(angle1)
                    rad2 = math.radians(angle2)
                    
                    point1_x = self.robot.x + dist1 * math.cos(rad1)
                    point1_y = self.robot.y + dist1 * math.sin(rad1)
                    point2_x = self.robot.x + dist2 * math.cos(rad2)
                    point2_y = self.robot.y + dist2 * math.sin(rad2)
                    
                    self.largest_path_points = [(point1_x, point1_y), (point2_x, point2_y)]

                    # If we don't already have a path target, set the midpoint of the
                    # largest path as the next navigation target and start following it.
                    # Only set the target if the largest path is in the LiDAR's front half
                    # relative to the sweep start heading (prevents selecting rear paths).
                    if self.largest_path_points and self.path_target is None:
                        # Only accept the path if it passes the front-half filter
                        if self.lidar.filter_path_by_direction(max_angle_offset=90):
                            # Additionally require the path to be on the robot's right side
                            # relative to the LiDAR sweep start heading (clockwise 0..180°)
                            start_h = self.lidar.start_heading % 360
                            path_h = self.lidar.largest_path_heading % 360
                            cw_diff = (path_h - start_h) % 360
                            # cw_diff in (0,180) means the path is on the right half
                            if 0 < cw_diff < 180:
                                p1, p2 = self.largest_path_points
                                mid_x = (p1[0] + p2[0]) / 2.0
                                mid_y = (p1[1] + p2[1]) / 2.0
                                self.path_target = (mid_x, mid_y)
                                self.following_path = True
            
            # Start a new sweep
            self.lidar.sweep_complete = False
            self.lidar.start_sweep(self.obstacles)
        
        # Check collisions
        self.collision_active = False
        for obstacle in self.obstacles:
            collision = False
            if isinstance(obstacle, LineObstacle):
                collision = CollisionDetector.circle_line_collision(self.robot, obstacle)
            else:
                collision = CollisionDetector.circle_rect_collision(self.robot, obstacle)
            
            if collision:
                self.collision_active = True
                break
        
        # Check for side obstacles
        self.check_side_obstacles()
        
        # Update automation if enabled
        if self.automation_enabled:
            self.automation.update()
    
    def check_side_obstacles(self):
        """Check for obstacles 15 degrees left and right of the robot's heading"""
        # Create mock lidar objects for side angle checks
        left_angle = (self.largest_path_heading - 90) % 360
        right_angle = (self.largest_path_heading + 90) % 360
        
        # Create temporary lidar mock objects
        left_lidar = type('obj', (object,), {'angle': left_angle, 'max_range': self.lidar.max_range})()
        right_lidar = type('obj', (object,), {'angle': right_angle, 'max_range': self.lidar.max_range})()
        
        # Calculate distances
        left_distance = CollisionDetector.calculate_lidar_distance(self.robot, left_lidar, self.obstacles)
        right_distance = CollisionDetector.calculate_lidar_distance(self.robot, right_lidar, self.obstacles)
        
        # Set warning flags if obstacles are too close
        self.obstacle_left = left_distance < self.side_obstacle_threshold
        self.obstacle_right = right_distance < self.side_obstacle_threshold
    
    def draw(self):
        """Draw all game objects"""
        self.screen.fill(BLACK)
        
        # Draw obstacles
        for obstacle in self.obstacles:
            obstacle.draw(self.screen)
        
        # Draw LiDAR ray
        self.lidar.draw(self.screen)
        
        # Draw largest path if available
        if self.show_largest_path and len(self.largest_path_points) == 2:
            point1, point2 = self.largest_path_points
            pygame.draw.line(self.screen, (0, 255, 0), 
                            (int(point1[0]), int(point1[1])), 
                            (int(point2[0]), int(point2[1])), 3)
            pygame.draw.circle(self.screen, (0, 255, 0), (int(point1[0]), int(point1[1])), 4)
            pygame.draw.circle(self.screen, (0, 255, 0), (int(point2[0]), int(point2[1])), 4)

        # Draw current path target (midpoint) if present
        if self.path_target is not None:
            tx, ty = self.path_target
            pygame.draw.circle(self.screen, (255, 215, 0), (int(tx), int(ty)), 6)
            pygame.draw.circle(self.screen, (255, 255, 255), (int(tx), int(ty)), 10, 1)
        
        # Draw heading arrow (best path direction)
        rad = math.radians(self.largest_path_heading)
        arrow_length = self.robot.size * 2.5
        arrow_end_x = self.robot.x + arrow_length * math.cos(rad)
        arrow_end_y = self.robot.y + arrow_length * math.sin(rad)
        
        # Draw arrow line in cyan
        pygame.draw.line(self.screen, (0, 255, 255), 
                        (int(self.robot.x), int(self.robot.y)), 
                        (int(arrow_end_x), int(arrow_end_y)), 3)
        
        # Draw arrowhead
        arrow_angle1 = self.largest_path_heading + 150
        arrow_angle2 = self.largest_path_heading - 150
        arrow_length_head = self.robot.size * 0.8
        
        head1_x = arrow_end_x + arrow_length_head * math.cos(math.radians(arrow_angle1))
        head1_y = arrow_end_y + arrow_length_head * math.sin(math.radians(arrow_angle1))
        head2_x = arrow_end_x + arrow_length_head * math.cos(math.radians(arrow_angle2))
        head2_y = arrow_end_y + arrow_length_head * math.sin(math.radians(arrow_angle2))
        
        pygame.draw.line(self.screen, (0, 255, 255), 
                        (int(arrow_end_x), int(arrow_end_y)), 
                        (int(head1_x), int(head1_y)), 3)
        pygame.draw.line(self.screen, (0, 255, 255), 
                        (int(arrow_end_x), int(arrow_end_y)), 
                        (int(head2_x), int(head2_y)), 3)
        
        # Draw side obstacle warning arrows
        # If obstacle on left, show arrow pointing right (move right)
        if self.obstacle_left:
            arrow_right_angle = 0  # Point right
            arrow_offset_y = -self.robot.size * 1.5
            arrow_start_x = self.robot.x
            arrow_start_y = self.robot.y + arrow_offset_y
            arrow_end_right_x = arrow_start_x + self.robot.size * 1.5 * math.cos(math.radians(arrow_right_angle))
            arrow_end_right_y = arrow_start_y + self.robot.size * 1.5 * math.sin(math.radians(arrow_right_angle))
            
            pygame.draw.line(self.screen, (255, 165, 0), 
                            (int(arrow_start_x), int(arrow_start_y)), 
                            (int(arrow_end_right_x), int(arrow_end_right_y)), 3)
            
            # Arrowhead for right arrow
            arrow_head_angle1 = arrow_right_angle + 150
            arrow_head_angle2 = arrow_right_angle - 150
            head_length = self.robot.size * 0.6
            head_right_1_x = arrow_end_right_x + head_length * math.cos(math.radians(arrow_head_angle1))
            head_right_1_y = arrow_end_right_y + head_length * math.sin(math.radians(arrow_head_angle1))
            head_right_2_x = arrow_end_right_x + head_length * math.cos(math.radians(arrow_head_angle2))
            head_right_2_y = arrow_end_right_y + head_length * math.sin(math.radians(arrow_head_angle2))
            
            pygame.draw.line(self.screen, (255, 165, 0), 
                            (int(arrow_end_right_x), int(arrow_end_right_y)), 
                            (int(head_right_1_x), int(head_right_1_y)), 3)
            pygame.draw.line(self.screen, (255, 165, 0), 
                            (int(arrow_end_right_x), int(arrow_end_right_y)), 
                            (int(head_right_2_x), int(head_right_2_y)), 3)
        
        # If obstacle on right, show arrow pointing left (move left)
        if self.obstacle_right:
            arrow_left_angle = 180  # Point left
            arrow_offset_y = self.robot.size * 1.5
            arrow_start_x = self.robot.x
            arrow_start_y = self.robot.y + arrow_offset_y
            arrow_end_left_x = arrow_start_x + self.robot.size * 1.5 * math.cos(math.radians(arrow_left_angle))
            arrow_end_left_y = arrow_start_y + self.robot.size * 1.5 * math.sin(math.radians(arrow_left_angle))
            
            #draws the line on the close obstacle arrow
            pygame.draw.line(self.screen, (255, 165, 0), 
                            (int(arrow_start_x), int(arrow_start_y)), 
                            (int(arrow_end_left_x), int(arrow_end_left_y)), 3)
            
            # Arrowhead for left arrow
            arrow_head_angle1 = arrow_left_angle + 150
            arrow_head_angle2 = arrow_left_angle - 150
            head_length = self.robot.size * 0.6
            head_left_1_x = arrow_end_left_x + head_length * math.cos(math.radians(arrow_head_angle1))
            head_left_1_y = arrow_end_left_y + head_length * math.sin(math.radians(arrow_head_angle1))
            head_left_2_x = arrow_end_left_x + head_length * math.cos(math.radians(arrow_head_angle2))
            head_left_2_y = arrow_end_left_y + head_length * math.sin(math.radians(arrow_head_angle2))
            
            pygame.draw.line(self.screen, (255, 165, 0), 
                            (int(arrow_end_left_x), int(arrow_end_left_y)), 
                            (int(head_left_1_x), int(head_left_1_y)), 3)
            pygame.draw.line(self.screen, (255, 165, 0), 
                            (int(arrow_end_left_x), int(arrow_end_left_y)), 
                            (int(head_left_2_x), int(head_left_2_y)), 3)
        
        # Draw robot
        self.robot.draw(self.screen)
        
        # Draw collision indicator
        if self.collision_active:
            pygame.draw.circle(self.screen, RED, 
                             (int(self.robot.x), int(self.robot.y)), 
                             self.robot.size + 5, 2)
            damage_text = pygame.font.Font(None, 36).render("COLLISION!", True, RED)
            self.screen.blit(damage_text, (WINDOW_WIDTH // 2 - 100, 30))
        
        # Draw status text
        font = pygame.font.Font(None, 24)
        angle_text = font.render(f"Angle: {int(self.robot.angle)}°", True, WHITE)
        pos_text = font.render(f"Position: ({int(self.robot.x)}, {int(self.robot.y)})", True, WHITE)
        status_text = font.render(f"Status: {'MOVING' if self.robot.is_moving else 'STOPPED'} | Automation: {'ON' if self.automation_enabled else 'OFF'}", 
                                 True, GREEN if not self.collision_active else RED)
        goal_text = font.render(f"Goal: Reach RIGHT side | Goal Direction: {int(self.goal_direction)}°", 
                               True, (0, 255, 255))
        instructions = font.render("SPACE: Toggle Automation | Arrow Keys/WASD: Manual control | ESC: Quit", 
                                 True, WHITE)
        
        self.screen.blit(angle_text, (10, 10))
        self.screen.blit(pos_text, (10, 35))
        self.screen.blit(status_text, (10, 60))
        self.screen.blit(goal_text, (10, 85))
        self.screen.blit(instructions, (10, WINDOW_HEIGHT - 30))
        
        # Draw LiDAR information
        lidar_font = pygame.font.Font(None, 20)
        lidar_text = lidar_font.render(
            f"LiDAR Angle: {int(self.lidar.angle)}° | Distance: {int(self.lidar.distance):.1f}px", 
            True, YELLOW
        )
        self.screen.blit(lidar_text, (10, 110))
        
        # Draw path information (persists until updated)
        if self.largest_path_width > 0:
            path_text = lidar_font.render(
                f"Largest Path Width: {int(self.largest_path_width):.1f}px | Heading: {int(self.largest_path_heading)}°", 
                True, (0, 255, 0)
            )
            self.screen.blit(path_text, (10, 135))
        
        pygame.display.flip()
    
    def run(self):
        """Main simulation loop"""
        while self.running:
            self.handle_input()
            self.update()
            self.draw()
            self.clock.tick(FPS)
        
        pygame.quit()


if __name__ == "__main__":
    simulation = SimulationManager()
    simulation.run()
