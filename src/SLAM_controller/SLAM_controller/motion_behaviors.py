import math
from geometry_msgs.msg import Twist


class MotionBehaviors:
    def __init__(self):
        self.front_obstacle_threshold = 0.55
        self.side_obstacle_threshold = 0.2
        self.stop_distance = 0.45
        self.linear_speed = 0.22
        self.angular_speed = 0.60
        self._prev_front_dist = float('inf')
        self._prev_direction = 'L'
        self._is_turning = False
        self._stuck_count = 0

    def compute_explore_cmd(self, front: float, left: float, right: float) -> Twist:
        """Autonomous exploration & mapping influenced by front and side clearances."""
        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0

        # Detect if wedged (front distance hasn't changed while blocked)
        if front < self.front_obstacle_threshold and abs(front - self._prev_front_dist) < 0.005:
            self._stuck_count += 1
        else:
            self._stuck_count = 0
        self._prev_front_dist = front

        # Unstick maneuver: back up slightly while turning
        if self._stuck_count > 25:
            cmd.linear.x = -0.10
            cmd.angular.z = self.angular_speed if self._prev_direction == 'L' else -self.angular_speed
            return cmd

        # 1. Front blocked -> Lock turn direction until front clears 0.70m (hysteresis stops twitching)
        if front < self.front_obstacle_threshold or (self._is_turning and front < 0.70):
            if not self._is_turning:
                self._prev_direction = 'L' if left >= right else 'R'
                self._is_turning = True

            cmd.linear.x = 0.0
            cmd.angular.z = self.angular_speed if self._prev_direction == 'L' else -self.angular_speed
            return cmd

        self._is_turning = False

        # 2. Side wall too close -> Slow down and turn sharply away
        if left < self.side_obstacle_threshold:
            cmd.linear.x = 0.05
            cmd.angular.z = -self.angular_speed  # Turn right

        elif right < self.side_obstacle_threshold:
            cmd.linear.x = 0.05
            cmd.angular.z = self.angular_speed   # Turn left

        # 3. Path clear -> Drive forward and continuously steer toward open space
        else:
            cmd.linear.x = self.linear_speed
            capped_left = min(left, 1.5)
            capped_right = min(right, 1.5)
            side_diff = capped_left - capped_right
            cmd.angular.z = max(-0.45, min(0.45, 0.6 * side_diff))

        return cmd

    def compute_goto_waypoint_cmd(
        self,
        curr_x: float,
        curr_y: float,
        curr_yaw: float,
        target_x: float,
        target_y: float,
        target_yaw: float,
        front: float,
        left: float,
        right: float
    ) -> tuple[Twist, bool]:
        """
        Drives back to the saved (x, y) spot where the AprilTag was seen,
        then turns to face target_yaw. Returns (cmd, reached_waypoint).
        """
        cmd = Twist()
        dx = target_x - curr_x
        dy = target_y - curr_y
        dist = math.hypot(dx, dy)

        # Reactive obstacle avoidance while returning to saved location
        if front < 0.45:
            cmd.linear.x = 0.0
            cmd.angular.z = self.angular_speed if left > right else -self.angular_speed
            return cmd, False

        # Step 1: Drive to the saved (x, y) coordinates (within 0.35m)
        if dist > 0.35:
            desired_heading = math.atan2(dy, dx)
            heading_err = math.atan2(
                math.sin(desired_heading - curr_yaw),
                math.cos(desired_heading - curr_yaw)
            )
            cmd.angular.z = max(-0.6, min(0.6, 1.2 * heading_err))
            # Slow down forward speed if turning sharply
            cmd.linear.x = self.linear_speed if abs(heading_err) < 0.5 else 0.05
            return cmd, False

        # Step 2: At the saved spot -> Rotate to face the saved tag bearing
        yaw_err = math.atan2(
            math.sin(target_yaw - curr_yaw),
            math.cos(target_yaw - curr_yaw)
        )
        if abs(yaw_err) > 0.15:
            cmd.linear.x = 0.0
            cmd.angular.z = max(-0.45, min(0.45, 1.0 * yaw_err))
            return cmd, False

        return Twist(), True

    def compute_tag_search_cmd(
        self,
        tag_visible: bool,
        tag_center_x: float,
        image_width: float,
        front_dist: float
    ) -> tuple[Twist, bool]:
        """Visual servoing: centers on live AprilTag and stops at safe LiDAR distance."""
        cmd = Twist()

        if not tag_visible:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            return cmd, False

        if front_dist <= self.stop_distance:
            return Twist(), True

        image_center_x = image_width / 2.0
        error_x = (tag_center_x - image_center_x) / image_center_x
        cmd.angular.z = -0.7 * error_x

        if front_dist > self.stop_distance + 0.25:
            cmd.linear.x = self.linear_speed * 0.85
        else:
            cmd.linear.x = 0.08

        return cmd, False
