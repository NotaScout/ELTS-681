import math
from sensor_msgs.msg import LaserScan


class LidarProcessor:
    def __init__(self, yaw_offset_deg: float = 180.0):
        """
        yaw_offset_deg: Rotation of LiDAR relative to robot's true front.
        Set to 0.0 if 0 rad is front, 180.0 if 0 rad is back, 90.0 / -90.0 if sideways.
        """
        self.yaw_offset_rad = math.radians(yaw_offset_deg)
        self.front_dist = float('inf')
        self.left_dist = float('inf')
        self.right_dist = float('inf')

    def update(self, msg: LaserScan):
        front_rays = []
        left_rays = []
        right_rays = []

        for i, r in enumerate(msg.ranges):
            # Ignore invalid readings
            if not (msg.range_min < r < msg.range_max) or math.isnan(r) or math.isinf(r):
                continue

            # Calculate true angle in robot frame, normalized to [-pi, pi]
            raw_angle = msg.angle_min + (i * msg.angle_increment)
            angle = math.atan2(
                math.sin(raw_angle + self.yaw_offset_rad),
                math.cos(raw_angle + self.yaw_offset_rad)
            )
            deg = math.degrees(angle)

            # Standard ROS REP-103 convention: 0 deg = Front, +90 deg = Left, -90 deg = Right
            if -30.0 <= deg <= 30.0:
                front_rays.append(r)
            elif 30.0 < deg <= 110.0:
                left_rays.append(r)
            elif -110.0 <= deg < -30.0:
                right_rays.append(r)

        self.front_dist = min(front_rays) if front_rays else float('inf')
        self.left_dist = min(left_rays) if left_rays else float('inf')
        self.right_dist = min(right_rays) if right_rays else float('inf')
