import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
import json
import math
import time


class MissionControllerNode(Node):
    def __init__(self):
        super().__init__('mission_controller_node')

        # --- State Machine Variables ---
        # States: 'IDLE', 'EXPLORE_AND_MAP', 'SEARCH_TAG', 'ARRIVED'
        self.state = 'IDLE'
        self.min_front_dist = float('inf')
        self.left_dist = float('inf')
        self.right_dist = float('inf')

        # Vision tracking data
        self.tag_visible = False
        self.last_tag_seen_time = 0.0
        self.tag_timeout = 0.8  # Seconds to remember tag between frames

        # --- Labels matching your HandDetector & ObjectDetectorWrapper ---
        # Update these strings if your detectors output slightly different names
        self.GESTURE_1_LABELS = {'open_palm', 'open palm', 'palm', 'five', 'paper'}
        self.GESTURE_2_LABELS = {'fist', 'closed_fist', 'closed fist', 'rock'}
        self.TARGET_TAG_LABELS = {'tag', 'apriltag', 'aruco', 'target', 'bottle', 'cup', 'stop sign'}

        # --- Safety & Tuning Parameters ---
        self.obstacle_threshold = 0.55   # Meters to trigger avoidance
        self.stop_distance = 0.45        # Meters to stop in front of visual tag
        self.linear_speed = 0.22         # m/s
        self.angular_speed = 0.55        # rad/s

        # --- 1. SUBSCRIBERS (Inputs) ---
        self.vision_sub = self.create_subscription(
            String,
            'robot_functions',   # Matches your ImageSubscriber publisher topic
            self.vision_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # --- 2. PUBLISHERS (Outputs) ---
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.hmi_pub = self.create_publisher(String, '/hmi/led', 10)
        self.status_pub = self.create_publisher(String, '/robot_status', 10)

        # --- 3. SLAM CONTROL SERVICE CLIENT ---
        self.slam_pause_client = self.create_client(
            SetBool, '/slam_toolbox/pause_new_measurements'
        )

        # Control Loop Timer (10 Hz) & Telemetry Timer (1 Hz)
        self.control_timer = self.create_timer(0.1, self.control_loop)
        self.status_timer = self.create_timer(1.0, self.publish_status)

        self.get_logger().info('Mission Controller listening on "robot_functions" and "/scan"...')
        self.trigger_hmi('SYSTEM_READY_BLUE')

    # =========================================================================
    # CALLBACKS
    # =========================================================================
    def vision_callback(self, msg: String):
        """Processes plain string detections published by ImageSubscriber."""
        detection = msg.data.strip().lower()

        if detection in ('none', ''):
            return

        # --- Gesture 1: Open Palm -> Start Autonomous Exploration & SLAM ---
        if detection in self.GESTURE_1_LABELS:
            if self.state != 'EXPLORE_AND_MAP':
                self.get_logger().info(f'Gesture 1 ("{detection}") -> Starting SLAM & Exploration')
                self.state = 'EXPLORE_AND_MAP'
                self.set_slam_paused(False)  # Enable SLAM mapping
                self.trigger_hmi('GESTURE_1_CONFIRMED_GREEN_BEEP')
            return

        # --- Gesture 2: Fist -> Turn OFF SLAM & Search for Visual Tag ---
        if detection in self.GESTURE_2_LABELS:
            if self.state != 'SEARCH_TAG':
                self.get_logger().info(f'Gesture 2 ("{detection}") -> Turning OFF SLAM & Searching for Tag')
                self.state = 'SEARCH_TAG'
                self.tag_visible = False
                self.set_slam_paused(True)   # Pause/Turn off SLAM mapping
                self.trigger_hmi('GESTURE_2_CONFIRMED_YELLOW_BEEP')
            return

        # --- Target Object / Visual Tag Detection ---
        if detection in self.TARGET_TAG_LABELS:
            self.tag_visible = True
            self.last_tag_seen_time = time.time()

    def scan_callback(self, msg: LaserScan):
        """Extracts minimum distances in front, left, and right cones from LiDAR."""
        ranges = msg.ranges
        num_readings = len(ranges)
        if num_readings == 0:
            return

        def get_min_range(slice_ranges):
            valid = [r for r in slice_ranges if msg.range_min < r < msg.range_max]
            return min(valid) if valid else float('inf')

        # Assuming 0 index is straight ahead
        cone = num_readings // 12  # ~30 degree slices
        front_ranges = ranges[:cone] + ranges[-cone:]
        left_ranges = ranges[cone:cone * 3]
        right_ranges = ranges[-cone * 3:-cone]

        self.min_front_dist = get_min_range(front_ranges)
        self.left_dist = get_min_range(left_ranges)
        self.right_dist = get_min_range(right_ranges)

    # =========================================================================
    # MAIN CONTROL LOOP (10 Hz)
    # =========================================================================
    def control_loop(self):
        cmd = Twist()

        # Expire tag visibility if not seen recently (prevents flickering stops)
        if self.tag_visible and (time.time() - self.last_tag_seen_time > self.tag_timeout):
            self.tag_visible = False

        if self.state in ('IDLE', 'ARRIVED'):
            self.cmd_vel_pub.publish(cmd)
            return

        # ---------------------------------------------------------------------
        # MODE 1: AUTONOMOUS EXPLORATION & MAPPING
        # ---------------------------------------------------------------------
        elif self.state == 'EXPLORE_AND_MAP':
            if self.min_front_dist < self.obstacle_threshold:
                cmd.linear.x = 0.0
                cmd.angular.z = self.angular_speed if self.left_dist > self.right_dist else -self.angular_speed
            else:
                cmd.linear.x = self.linear_speed
                if self.left_dist < 0.45:
                    cmd.angular.z = -0.3
                elif self.right_dist < 0.45:
                    cmd.angular.z = 0.3

        # ---------------------------------------------------------------------
        # MODE 2: VISUAL TAG SEARCH & PROXIMITY ARRIVAL
        # ---------------------------------------------------------------------
        elif self.state == 'SEARCH_TAG':
            if not self.tag_visible:
                # Rotate slowly to scan the room for the target object/tag
                cmd.linear.x = 0.0
                cmd.angular.z = 0.35  # Slow rotation so camera doesn't motion-blur
            else:
                # Tag is in camera view! Check LiDAR distance to stop safely
                if self.min_front_dist <= self.stop_distance:
                    self.get_logger().info('Target reached! Stopping safely.')
                    self.state = 'ARRIVED'
                    self.trigger_hmi('ARRIVED_SOLID_PURPLE_CHIME')
                    self.cmd_vel_pub.publish(Twist())
                    return

                # Drive forward toward the detected tag/object
                cmd.angular.z = 0.0
                if self.min_front_dist > self.stop_distance + 0.20:
                    cmd.linear.x = self.linear_speed * 0.8
                else:
                    cmd.linear.x = 0.08  # Slow creep for final approach

        self.cmd_vel_pub.publish(cmd)

    # =========================================================================
    # HELPER METHODS (SLAM, HMI, Telemetry)
    # =========================================================================
    def set_slam_paused(self, pause: bool):
        """Pauses or resumes slam_toolbox mapping."""
        if not self.slam_pause_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('SLAM pause service (/slam_toolbox/pause_new_measurements) not found.')
            return

        req = SetBool.Request()
        req.data = pause
        future = self.slam_pause_client.call_async(req)
        future.add_done_callback(
            lambda f: self.get_logger().info(f'SLAM Mapping Paused = {pause}')
        )

    def trigger_hmi(self, pattern: str):
        """Publishes LED/Audio trigger commands to /hmi/led."""
        msg = String()
        msg.data = pattern
        self.hmi_pub.publish(msg)

    def publish_status(self):
        """Publishes periodic state telemetry to /robot_status."""
        status_payload = {
            'state': self.state,
            'slam_active': self.state == 'EXPLORE_AND_MAP',
            'front_clearance_m': round(self.min_front_dist, 2) if not math.isinf(self.min_front_dist) else -1.0,
            'tag_visible': self.tag_visible
        }
        msg = String()
        msg.data = json.dumps(status_payload)
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_vel_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
