import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool
from apriltag_msgs.msg import AprilTagDetectionArray
import json
import math
import time

from lidar_processor import LidarProcessor
from motion_behaviors import MotionBehaviors


class MissionControllerNode(Node):
    def __init__(self):
        super().__init__('mission_controller_node')

        self.lidar = LidarProcessor(yaw_offset_deg=0.0)
        self.motion = MotionBehaviors()

        # --- State Machine ---
        self.state = 'IDLE'  # 'IDLE', 'EXPLORE_AND_MAP', 'SEARCH_TAG', 'ARRIVED'

        # --- Robot Odometry Pose ---
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0

        # --- AprilTag Tracking & Saved Memory ---
        self.tag_visible = False
        self.tag_center_x = 320.0
        self.image_width = 640.0
        self.target_tag_id = None
        self.last_tag_seen_time = 0.0
        self.tag_timeout = 0.8

        # Stores (x, y, bearing_yaw) when tag is spotted during mapping
        self.saved_tag_pose = None
        self.navigating_to_saved = False

        # --- Gesture Labels ---
        self.GESTURE_1_LABELS = {'open_palm', 'open palm', 'palm', 'five', 'paper'}
        self.GESTURE_2_LABELS = {'fist', 'closed_fist', 'closed fist', 'rock'}

        # --- Subscribers ---
        self.gesture_sub = self.create_subscription(
            String, 'robot_functions', self.gesture_callback, 10
        )
        self.tag_sub = self.create_subscription(
            AprilTagDetectionArray, '/detections', self.tag_callback, 10
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, qos_profile_sensor_data
        )

        # --- Publishers ---
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.hmi_pub = self.create_publisher(String, '/hmi/led', 10)
        self.status_pub = self.create_publisher(String, '/robot_status', 10)

        # --- SLAM Pause Service ---
        self.slam_pause_client = self.create_client(
            SetBool, '/slam_toolbox/pause_new_measurements'
        )

        self.control_timer = self.create_timer(0.1, self.control_loop)
        self.status_timer = self.create_timer(1.0, self.publish_status)

        self.get_logger().info('Modular Mission Controller with Tag Memory initialized.')
        self.trigger_hmi('SYSTEM_READY_BLUE')

    # =========================================================================
    # CALLBACKS
    # =========================================================================
    def odom_callback(self, msg: Odometry):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y

        # Convert quaternion to yaw
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

    def gesture_callback(self, msg: String):
        gesture = msg.data.strip().lower()

        if gesture in self.GESTURE_1_LABELS and self.state != 'EXPLORE_AND_MAP':
            self.get_logger().info(f'Gesture 1 ("{gesture}") -> Starting SLAM & Exploration')
            self.state = 'EXPLORE_AND_MAP'
            self.set_slam_paused(False)
            self.trigger_hmi('GESTURE_1_CONFIRMED_GREEN_BEEP')

        elif gesture in self.GESTURE_2_LABELS and self.state != 'SEARCH_TAG':
            self.get_logger().info(f'Gesture 2 ("{gesture}") -> Turning OFF SLAM & Searching for Tag')
            self.state = 'SEARCH_TAG'
            self.tag_visible = False
            # If we spotted the tag earlier during mapping, head back there first!
            self.navigating_to_saved = (self.saved_tag_pose is not None)
            self.set_slam_paused(True)
            self.trigger_hmi('GESTURE_2_CONFIRMED_YELLOW_BEEP')

    def tag_callback(self, msg: AprilTagDetectionArray):
        if not msg.detections:
            return

        for detection in msg.detections:
            if self.target_tag_id is None or detection.id == self.target_tag_id:
                self.tag_visible = True
                self.tag_center_x = detection.centre.x
                self.last_tag_seen_time = time.time()

                # Save/update tag sighting location whenever seen (especially during mapping)
                # Adjust bearing slightly using horizontal camera offset (~60 deg horizontal FOV)
                image_center_x = self.image_width / 2.0
                norm_x = (self.tag_center_x - image_center_x) / image_center_x
                camera_angle_offset = -norm_x * math.radians(30.0)
                tag_bearing = self.robot_yaw + camera_angle_offset

                if self.saved_tag_pose is None and self.state == 'EXPLORE_AND_MAP':
                    self.get_logger().info(
                        f'AprilTag spotted during mapping! Saved location: '
                        f'x={self.robot_x:.2f}, y={self.robot_y:.2f}'
                    )
                    self.trigger_hmi('TAG_MEMORIZED_FLASH')

                self.saved_tag_pose = (self.robot_x, self.robot_y, tag_bearing)
                break

    def scan_callback(self, msg: LaserScan):
        self.lidar.update(msg)

    # =========================================================================
    # CONTROL LOOP
    # =========================================================================
    def control_loop(self):
        if self.tag_visible and (time.time() - self.last_tag_seen_time > self.tag_timeout):
            self.tag_visible = False

        if self.state in ('IDLE', 'ARRIVED'):
            self.cmd_vel_pub.publish(Twist())
            return

        if self.state == 'EXPLORE_AND_MAP':
            cmd = self.motion.compute_explore_cmd(
                self.lidar.front_dist,
                self.lidar.left_dist,
                self.lidar.right_dist
            )
            self.cmd_vel_pub.publish(cmd)

        elif self.state == 'SEARCH_TAG':
            # If the live camera already sees the tag, align & approach immediately
            if self.tag_visible:
                self.navigating_to_saved = False

            # If we have a saved pose from mapping and haven't re-acquired visual lock yet
            if self.navigating_to_saved and self.saved_tag_pose is not None:
                tx, ty, tyaw = self.saved_tag_pose
                cmd, reached = self.motion.compute_goto_waypoint_cmd(
                    self.robot_x, self.robot_y, self.robot_yaw,
                    tx, ty, tyaw,
                    self.lidar.front_dist, self.lidar.left_dist, self.lidar.right_dist
                )
                self.cmd_vel_pub.publish(cmd)
                if reached:
                    self.get_logger().info('Arrived at saved tag area; scanning visually...')
                    self.navigating_to_saved = False
                return

            # Visual servoing / room scan fallback
            cmd, arrived = self.motion.compute_tag_search_cmd(
                self.tag_visible,
                self.tag_center_x,
                self.image_width,
                self.lidar.front_dist
            )
            self.cmd_vel_pub.publish(cmd)

            if arrived:
                self.get_logger().info('AprilTag reached! Stopping safely.')
                self.state = 'ARRIVED'
                self.trigger_hmi('ARRIVED_SOLID_PURPLE_CHIME')

    # =========================================================================
    # HELPERS
    # =========================================================================
    def set_slam_paused(self, pause: bool):
        if not self.slam_pause_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn('SLAM pause service unavailable.')
            return
        req = SetBool.Request()
        req.data = pause
        self.slam_pause_client.call_async(req)

    def trigger_hmi(self, pattern: str):
        msg = String()
        msg.data = pattern
        self.hmi_pub.publish(msg)

    def publish_status(self):
        def fmt(val):
            return round(val, 2) if not math.isinf(val) else -1.0

        status_payload = {
            'state': self.state,
            'slam_active': self.state == 'EXPLORE_AND_MAP',
            'front_m': fmt(self.lidar.front_dist),
            'left_m': fmt(self.lidar.left_dist),
            'right_m': fmt(self.lidar.right_dist),
            'tag_visible': self.tag_visible,
            'tag_saved': self.saved_tag_pose is not None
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
