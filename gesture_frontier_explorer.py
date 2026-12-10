import math
import time
from action_msgs.msg import GoalStatus
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PointStamped, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from scipy.ndimage import label
from std_msgs.msg import String
import tf2_geometry_msgs
from tf2_ros import Buffer, TransformListener


class GestureTagExplorer(Node):

  def __init__(self):
    super().__init__('gesture_tag_explorer')

    # --- CONFIGURATION ---
    self.gesture_topic = 'robot_functions'
    self.detections_topic = '/detections'
    self.tag_family = 'tag36h11'  # Matches -p family:=36h11 parameter
    self.standoff_distance = 0.5  # Meters to stop in front of the AprilTag
    self.fist_cooldown = (
        3.0  # Seconds before a repeated 'fist' triggers a reset
    )

    # --- STATE VARIABLES ---
    self.state = 'IDLE'  # States: IDLE, MAPPING, GOING_TO_TAG
    self.saved_tag_goal = (
        None  # Stores PoseStamped in 'map' frame (in front of tag)
    )
    self.is_navigating = False
    self.current_goal_handle = None
    self.current_target_xy = None
    self.failed_frontiers = []

    # Debounce tracking for continuous camera frames
    self.last_gesture = 'none'
    self.last_fist_time = 0.0

    # --- TF2 BUFFER ---
    self.tf_buffer = Buffer()
    self.tf_listener = TransformListener(self.tf_buffer, self)

    # --- SUBSCRIBERS & ACTION CLIENTS ---
    self.gesture_sub = self.create_subscription(
        String, self.gesture_topic, self.gesture_callback, 10
    )
    self.tag_sub = self.create_subscription(
        AprilTagDetectionArray, self.detections_topic, self.tag_callback, 10
    )
    self.map_sub = self.create_subscription(
        OccupancyGrid, '/map', self.map_callback, 10
    )
    self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    self.get_logger().info(
        'GestureTagExplorer ready! Show "fist" to map, "open_palm" to go to'
        ' tag/stop.'
    )

  # =========================================================================
  # 1. GESTURE CALLBACK (Debounced for continuous camera frames)
  # =========================================================================
  def gesture_callback(self, msg: String):
    gesture = msg.data.strip().lower()
    now = time.time()

    if gesture not in ('fist', 'open_palm'):
      self.last_gesture = gesture
      return

    if gesture == 'fist':
      is_new_fist = self.last_gesture != 'fist'
      cooldown_elapsed = (now - self.last_fist_time) > self.fist_cooldown

      if is_new_fist or cooldown_elapsed:
        self.last_fist_time = now
        self.get_logger().info(
            'FIST detected -> Resetting AprilTag memory & starting/restarting'
            ' mapping!'
        )
        self.saved_tag_goal = None
        self.failed_frontiers.clear()
        self.cancel_current_goal()
        self.state = 'MAPPING'

    elif gesture == 'open_palm':
      if self.last_gesture != 'open_palm':
        if self.saved_tag_goal is not None:
          self.get_logger().info(
              'OPEN PALM detected -> Going to stored AprilTag location!'
          )
          self.state = 'GOING_TO_TAG'
          self.cancel_current_goal()
          self.send_nav_goal(self.saved_tag_goal)
        else:
          self.get_logger().info(
              'OPEN PALM detected (no AprilTag in history) -> Stopping robot.'
          )
          self.state = 'IDLE'
          self.cancel_current_goal()

    self.last_gesture = gesture

  # =========================================================================
  # 2. APRILTAG CALLBACK (Reads /detections + looks up TF2 pose)
  # =========================================================================
  def tag_callback(self, msg: AprilTagDetectionArray):
    if self.state != 'MAPPING' or not msg.detections:
      return

    # Grab the first detected tag
    detection = msg.detections[0]
    # apriltag_ros publishes TF frames formatted as "<family>:<id>" (e.g., "tag36h11:0")
    tag_frame = f'{detection.family}:{detection.id}'

    try:
      # 1. Find the tag's center in the 'map' frame
      tag_origin = PointStamped()
      tag_origin.header.frame_id = tag_frame
      tag_origin.header.stamp = rclpy.time.Time().to_msg()
      tag_in_map = self.tf_buffer.transform(
          tag_origin, 'map', timeout=Duration(seconds=0.3)
      )

      # 2. Find a standoff point 0.5m in front of the tag (+Z in apriltag_ros points out of tag face)
      standoff_pt = PointStamped()
      standoff_pt.header.frame_id = tag_frame
      standoff_pt.header.stamp = rclpy.time.Time().to_msg()
      standoff_pt.point.z = float(self.standoff_distance)
      standoff_in_map = self.tf_buffer.transform(
          standoff_pt, 'map', timeout=Duration(seconds=0.3)
      )

      # 3. Compute yaw angle so the robot faces the tag from the standoff point
      dx = tag_in_map.point.x - standoff_in_map.point.x
      dy = tag_in_map.point.y - standoff_in_map.point.y
      face_tag_yaw = math.atan2(dy, dx)

      goal_pose = PoseStamped()
      goal_pose.header.frame_id = 'map'
      goal_pose.header.stamp = self.get_clock().now().to_msg()
      goal_pose.pose.position.x = standoff_in_map.point.x
      goal_pose.pose.position.y = standoff_in_map.point.y
      goal_pose.pose.orientation.z = math.sin(face_tag_yaw / 2.0)
      goal_pose.pose.orientation.w = math.cos(face_tag_yaw / 2.0)

      if self.saved_tag_goal is None:
        self.get_logger().info(
            f'Detected {tag_frame}! Saved standoff goal at '
            f'({goal_pose.pose.position.x:.2f}, {goal_pose.pose.position.y:.2f}). '
            'Continuing mapping...'
        )
      self.saved_tag_goal = goal_pose

    except Exception as e:
      # Note: If TF frame name differs (e.g., "tag_0"), check with `ros2 run tf2_ros tf2_echo map <frame>`
      self.get_logger().debug(f'Waiting for TF for {tag_frame}: {e}')

  # =========================================================================
  # 3. FRONTIER EXPLORATION CALLBACK (Runs only in MAPPING state)
  # =========================================================================
  def map_callback(self, msg: OccupancyGrid):
    if self.state != 'MAPPING' or self.is_navigating:
      return

    width, height = msg.info.width, msg.info.height
    res = msg.info.resolution
    origin_x, origin_y = msg.info.origin.position.x, msg.info.origin.position.y
    grid = np.array(msg.data, dtype=np.int8).reshape((height, width))

    free = (grid >= 0) & (grid < 25)
    unknown = grid == -1

    has_unknown_neighbor = (
        np.roll(unknown, 1, axis=0)
        | np.roll(unknown, -1, axis=0)
        | np.roll(unknown, 1, axis=1)
        | np.roll(unknown, -1, axis=1)
    )
    frontier_mask = free & has_unknown_neighbor

    structure_8 = np.ones((3, 3), dtype=int)
    labeled_array, num_features = label(frontier_mask, structure=structure_8)

    if num_features == 0:
      self.get_logger().info('Exploration complete: No frontiers left.')
      self.state = 'IDLE'
      return

    valid_centroids = []
    for cluster_id in range(1, num_features + 1):
      ys, xs = np.where(labeled_array == cluster_id)
      if len(xs) < 4:
        continue
      cx = origin_x + (np.mean(xs) + 0.5) * res
      cy = origin_y + (np.mean(ys) + 0.5) * res

      if any(
          math.hypot(cx - fx, cy - fy) < 0.4
          for fx, fy in self.failed_frontiers
      ):
        continue

      valid_centroids.append((cx, cy))

    if not valid_centroids:
      self.get_logger().info('No reachable frontiers remaining.')
      self.state = 'IDLE'
      return

    target_x, target_y = valid_centroids[0]
    self.current_target_xy = (target_x, target_y)

    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = self.get_clock().now().to_msg()
    goal_pose.pose.position.x = float(target_x)
    goal_pose.pose.position.y = float(target_y)
    goal_pose.pose.orientation.w = 1.0

    self.send_nav_goal(goal_pose)

  # =========================================================================
  # 4. NAV2 ACTION HELPERS
  # =========================================================================
  def send_nav_goal(self, pose_stamped: PoseStamped):
    if not self.nav_client.wait_for_server(timeout_sec=2.0):
      self.get_logger().warn('Waiting for Nav2 action server...')
      return

    self.is_navigating = True
    goal_msg = NavigateToPose.Goal()
    goal_msg.pose = pose_stamped

    self.get_logger().info(
        f'[{self.state}] Navigating to ({pose_stamped.pose.position.x:.2f}, '
        f'{pose_stamped.pose.position.y:.2f})'
    )
    future = self.nav_client.send_goal_async(goal_msg)
    future.add_done_callback(self.goal_response_callback)

  def goal_response_callback(self, future):
    goal_handle = future.result()
    if not goal_handle.accepted:
      self.get_logger().warn('Goal rejected by Nav2.')
      if self.state == 'MAPPING' and self.current_target_xy:
        self.failed_frontiers.append(self.current_target_xy)
      self.is_navigating = False
      return

    self.current_goal_handle = goal_handle
    result_future = goal_handle.get_result_async()
    result_future.add_done_callback(self.goal_result_callback)

  def goal_result_callback(self, future):
    status = future.result().status
    self.is_navigating = False
    self.current_goal_handle = None

    if self.state == 'GOING_TO_TAG':
      if status == GoalStatus.STATUS_SUCCEEDED:
        self.get_logger().info('Arrived in front of AprilTag! Stopped.')
      else:
        self.get_logger().warn(
            'Navigation to AprilTag ended before reaching target.'
        )
      self.state = 'IDLE'

        elif self.state == 'MAPPING':
          if status != GoalStatus.STATUS_SUCCEEDED and self.current_target_xy:
            self.failed_frontiers.append(self.current_target_xy)

    def cancel_current_goal(self):
      if self.current_goal_handle is not None:
        self.get_logger().info('Canceling active Nav2 goal...')
        self.current_goal_handle.cancel_goal_async()
        self.current_goal_handle = None
      self.is_navigating = False


def main():
  rclpy.init()
  node = GestureTagExplorer()
  rclpy.spin(node)
  rclpy.shutdown()

if __name__ == '__main__':
  main()
