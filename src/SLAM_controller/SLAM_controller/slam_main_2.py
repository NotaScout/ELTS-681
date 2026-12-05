import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool
# from std_srvs.srv import SetBool
from slam_toolbox.srv import Pause
from apriltag_msgs.msg import AprilTagDetectionArray
from nav2_msgs.action import NavigateToPose

from tf2_ros import Buffer, TransformListener, TransformException
from lidar_processor import LidarProcessor
from motion_behaviors import MotionBehaviors


class MissionControllerNode(Node):
    def __init__(self):
        super().__init__('mission_controller_node')

        self.lidar = LidarProcessor(yaw_offset_deg=0.0)
        self.motion = MotionBehaviors()

        # --- State Machine ---
        # States: 'IDLE', 'EXPLORE_AND_MAP', 'NAV_TO_SAVED_TAG', 'VISUAL_APPROACH', 'ARRIVED'
        self.state = 'IDLE'

        # --- TF Listener (for accurate map-frame poses instead of drifting /odom) ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- AprilTag Tracking & Saved Memory ---
        self.tag_visible = False
        self.tag_center_x = 320.0
        self.image_width = 640.0
        self.target_tag_id = None
        self.last_tag_seen_time = 0.0
        self.tag_timeout = 0.8

        # Stores PoseStamped in the 'map' frame when tag is spotted during mapping
        self.saved_tag_pose = None
        self.nav_goal_handle = None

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

        # --- Publishers ---
        # Used ONLY for visual servoing / spin search when Nav2 is not active
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.explore_resume_pub = self.create_publisher(Bool, '/explore/resume', 10)
        self.status_pub = self.create_publisher(String, '/robot_status', 10)

        # --- Nav2 Action Client & SLAM Service ---
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.slam_pause_client = self.create_client(
            SetBool, '/slam_toolbox/pause_new_measurements'
        )

        # Ensure explore_lite starts paused until Gesture 1 is shown
        self.set_exploration_active(False)

        self.control_timer = self.create_timer(0.1, self.control_loop)
        self.status_timer = self.create_timer(1.0, self.publish_status)

        self.get_logger().info('Nav2 + Explore_Lite Mission Controller initialized.')

    # =========================================================================
    # TF HELPER (Get accurate robot pose in 'map' frame)
    # =========================================================================
    def get_map_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            x = t.transform.translation.x
            y = t.transform.translation.y
            q = t.transform.rotation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            yaw = math.atan2(siny_cosp, cosy_cosp)
            return x, y, yaw
        except TransformException:
            return None

    # =========================================================================
    # CALLBACKS
    # =========================================================================
    def gesture_callback(self, msg: String):
        gesture = msg.data.strip().lower()

        # GESTURE 1: Start Autonomous Frontier Exploration
        if gesture in self.GESTURE_1_LABELS and self.state != 'EXPLORE_AND_MAP':
            self.get_logger().info(f'Gesture 1 ("{gesture}") -> Starting Nav2 Frontier Exploration')
            self.cancel_nav2_goal()
            self.state = 'EXPLORE_AND_MAP'
            self.set_slam_paused(False)
            self.set_exploration_active(True)

        # GESTURE 2: Stop Exploration & Return to Saved AprilTag
        elif gesture in self.GESTURE_2_LABELS and self.state not in ('NAV_TO_SAVED_TAG', 'VISUAL_APPROACH'):
            self.get_logger().info(f'Gesture 2 ("{gesture}") -> Pausing SLAM/Explore & Heading to Tag')
            self.set_exploration_active(False)
            self.set_slam_paused(True)
            self.tag_visible = False

            if self.saved_tag_pose is not None:
                self.state = 'NAV_TO_SAVED_TAG'
                self.send_nav2_goal(self.saved_tag_pose)
            else:
                self.get_logger().warn('No saved tag location yet; starting visual spin search.')
                self.state = 'VISUAL_APPROACH'

    def tag_callback(self, msg: AprilTagDetectionArray):
        if not msg.detections:
            return

        for detection in msg.detections:
            if self.target_tag_id is None or detection.id == self.target_tag_id:
                self.tag_visible = True
                self.tag_center_x = detection.centre.x
                self.last_tag_seen_time = time.time()

                # Record robot's map-frame pose + bearing toward the tag
                pose = self.get_map_pose()
                if pose is not None:
                    rx, ry, ryaw = pose
                    image_center_x = self.image_width / 2.0
                    norm_x = (self.tag_center_x - image_center_x) / image_center_x
                    tag_bearing = ryaw - norm_x * math.radians(30.0)

                    if self.saved_tag_pose is None and self.state == 'EXPLORE_AND_MAP':
                        self.get_logger().info(
                            f'AprilTag spotted during mapping! Saved map pose: ({rx:.2f}, {ry:.2f})'
                        )

                    self.saved_tag_pose = self.create_pose_stamped(rx, ry, tag_bearing)
                break

    def scan_callback(self, msg: LaserScan):
        self.lidar.update(msg)

    # =========================================================================
    # NAV2 & EXPLORE_LITE CONTROL
    # =========================================================================
    def set_exploration_active(self, active: bool):
        msg = Bool()
        msg.data = active
        self.explore_resume_pub.publish(msg)

    def create_pose_stamped(self, x: float, y: float, yaw: float) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def send_nav2_goal(self, pose_stamped: PoseStamped):
        if not self.nav_to_pose_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Nav2 navigate_to_pose action server not available!')
            self.state = 'VISUAL_APPROACH'
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose_stamped

        send_goal_future = self.nav_to_pose_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.nav2_goal_response_callback)

    def nav2_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Nav2 rejected saved tag goal; switching to visual search.')
            self.state = 'VISUAL_APPROACH'
            return

        self.nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.nav2_result_callback)

    def nav2_result_callback(self, future):
        self.nav_goal_handle = None
        if self.state == 'NAV_TO_SAVED_TAG':
            self.get_logger().info('Nav2 reached saved tag vantage point -> Switching to fine visual approach.')
            self.state = 'VISUAL_APPROACH'

    def cancel_nav2_goal(self):
        if self.nav_goal_handle is not None:
            self.nav_goal_handle.cancel_goal_async()
            self.nav_goal_handle = None

    # =========================================================================
    # CONTROL LOOP (Only drives /cmd_vel during final visual alignment)
    # =========================================================================
    def control_loop(self):
        if self.tag_visible and (time.time() - self.last_tag_seen_time > self.tag_timeout):
            self.tag_visible = False

        # Do NOT publish /cmd_vel while Nav2 is driving (EXPLORE_AND_MAP or NAV_TO_SAVED_TAG)
        if self.state in ('EXPLORE_AND_MAP', 'NAV_TO_SAVED_TAG'):
            return

        if self.state in ('IDLE', 'ARRIVED'):
            self.cmd_vel_pub.publish(Twist())
            return

        # Fine visual alignment & LiDAR proximity stop once Nav2 brings us to the tag area
        if self.state == 'VISUAL_APPROACH':
            cmd, arrived = self.motion.compute_tag_search_cmd(
                self.tag_visible,
                self.tag_center_x,
                self.image_width,
                self.lidar.front_dist
            )
            self.cmd_vel_pub.publish(cmd)

            if arrived:
                self.get_logger().info('AprilTag reached safely via LiDAR proximity check!')
                self.cmd_vel_pub.publish(Twist())
                self.state = 'ARRIVED'

    def set_slam_paused(self, paused: bool):
        if not self.slam_pause_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('SLAM pause service unavailable!')
            return

        req = SetBool.Request()
        req.data = paused

        future = self.slam_pause_client.call_async(req)
        future.add_done_callback(
            lambda future: self.slam_pause_response_callback(future, paused)
        )


    def slam_pause_response_callback(self, future, paused):
        try:
            response = future.result()

            if response.success:
                state = "PAUSED" if paused else "RESUMED"
                self.get_logger().info(
                    f'SLAM successfully {state}: {response.message}'
                )
            else:
                self.get_logger().error(
                    f'SLAM failed to change pause state: {response.message}'
                )

        except Exception as e:
            self.get_logger().error(f'SLAM service call failed: {e}')

    def publish_status(self):
        msg = String()
        msg.data = self.state
        self.status_pub.publish(msg)
def main(args=None):
    rclpy.init(args=args)
    node = MissionControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
if __name__ == '__main__':
    main()