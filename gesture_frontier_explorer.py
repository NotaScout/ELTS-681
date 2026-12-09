import math
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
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

    # --- CONFIGURATION (Update these to match your topics) ---
    self.gesture_topic = '/hand_gesture'  # Expected: std_msgs/String ("fist", "open_palm")
    self.tag_topic = '/apriltag/pose'  # Expected: geometry_msgs/PoseStamped (relative to robot/camera)
    self.standoff_distance = 0.5  # Meters to stop in front of the AprilTag

    # --- STATE VARIABLES ---
    self.state = 'IDLE'  # States: IDLE, MAPPING, GOING_TO_TAG
    self.saved_tag_goal = (
        None  # Stores PoseStamped in 'map' frame (in front of tag)
    )
    self.is_navigating = False
    self.current_goal_handle = None
    self.failed_frontiers = []  # Blacklist for unreachable frontiers

    # --- TF2 BUFFER (To convert tag pose from robot frame -> map frame) ---
    self.tf_buffer = Buffer()
    self.tf_listener = TransformListener(self.tf_buffer, self)

    # --- SUBSCRIBERS & ACTION CLIENTS ---
    self.gesture_sub = self.create_subscription(
        String, self.gesture_topic, self.gesture_callback, 10
    )
    self.tag_sub = self.create_subscription(
        PoseStamped, self.tag_topic, self.tag_callback, 10
    )
    self.map_sub = self.create_subscription(
        OccupancyGrid, '/map', self.map_callback, 10
    )
    self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    self.get_logger().info(
        'GestureTagExplorer ready! Waiting for "fist" or "open_palm"...'
    )

  # =========================================================================
  # 1. GESTURE CALLBACK (State Transitions)
  # =========================================================================
  def gesture_callback(self, msg: String):
    gesture = msg.data.strip().lower()

    if gesture == 'fist':
      # Bonus: Reset stored AprilTag, clear frontier blacklist, and restart mapping
      self.get_logger().info(
          'FIST detected -> Resetting tag memory & starting/restarting'
          ' mapping!'
      )
      self.saved_tag_goal = None
      self.failed_frontiers.clear()
      self.cancel_current_goal()
      self.state = 'MAPPING'

    elif gesture == 'open_palm':
      if self.saved_tag_goal is not None:
        if self.state != 'GOING_TO_TAG':
          self.get_logger().info(
              'OPEN PALM detected -> Navigating to saved AprilTag!'
          )
          self.state = 'GOING_TO_TAG'
          self.cancel_current_goal()
          self.send_nav_goal(self.saved_tag_goal)
      else:
        if self.state != 'IDLE':
          self.get_logger().info(
              'OPEN PALM detected (no AprilTag in history) -> Stopping robot.'
          )
        self.state = 'IDLE'
        self.cancel_current_goal()

  # =========================================================================
  # 2. APRILTAG CALLBACK (Transform to 'map' frame & compute standoff pose)
  # =========================================================================
  def tag_callback(self, msg: PoseStamped):
    # Only record tags while actively mapping (or remove this 'if' to record anytime)
    if self.state != 'MAPPING':
      return

    try:
      # Transform tag pose from camera/base frame into the global 'map' frame
      transform = self.tf_buffer.lookup_transform(
          'map',
          msg.header.frame_id,
          rclpy.time.Time(),
          timeout=Duration(seconds=0.5),
      )
      tag_in_map = tf2_geometry_msgs.do_transform_pose_stamped(msg, transform)

      # Calculate a standoff point 0.5m in front of the tag
      # Assumes tag's Z-axis points outward from the tag face (standard AprilTag convention)
      q = tag_in_map.pose.orientation
      # Extract yaw from quaternion
      siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
      cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
      tag_yaw = math.atan2(siny_cosp, cosy_cosp)

      goal_pose = PoseStamped()
      goal_pose.header.frame_id = 'map'
      goal_pose.header.stamp = self.get_clock().now().to_msg()

      # Step back by standoff_distance along the tag's normal vector
      goal_pose.pose.position.x = (
          tag_in_map.pose.position.x
          + self.standoff_distance * math.cos(tag_yaw)
      )
      goal_pose.pose.position.y = (
          tag_in_map.pose.position.y
          + self.standoff_distance * math.sin(tag_yaw)
      )

      # Face the robot toward the tag (opposite of tag_yaw)
      face_tag_yaw = tag_yaw + math.pi
      goal_pose.pose.orientation.z = math.sin(face_tag_yaw / 2.0)
      goal_pose.pose.orientation.w = math.cos(face_tag_yaw / 2.0)

      if self.saved_tag_goal is None:
        self.get_logger().info(
            f'AprilTag detected and stored at map ({goal_pose.pose.position.x:.2f}, '
            f'{goal_pose.pose.position.y:.2f}). Continuing exploration...'
        )
      self.saved_tag_goal = goal_pose

    except Exception as e:
      self.get_logger().warn(
          f'Could not transform AprilTag pose to map frame: {e}'
      )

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

      # Skip blacklisted frontiers that Nav2 previously failed to reach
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
    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = self.get_clock().now().to_msg()
    goal_pose.pose.position.x = float(target_x)
    goal_pose.pose.position.y = float(target_y)
    goal_pose.pose.orientation.w = 1.0

    self.send_nav_goal(goal_pose)

  # =========================================================================
  # 4. NAV2 ACTION HELPERS (Send & Cancel Goals)
  # =========================================================================
  def send_nav_goal(self, pose_stamped: PoseStamped):
    if not self.nav_client.wait_for_server(timeout_sec=2.0):
      self.get_logger().warn('Waiting for Nav2 action server...')
      return

    self.is_navigating = True
    goal_msg = NavigateToPose.Goal()
    goal_msg.pose = pose_stamped

    self.get_logger().info(
        f'[{self.state}] Sending Nav2 goal -> ({pose_stamped.pose.position.x:.2f}, '
        f'{pose_stamped.pose.position.y:.2f})'
    )
    future = self.nav_client.send_goal_async(goal_msg)
    future.add_done_callback(self.goal_response_callback)

  def goal_response_callback(self, future):
    goal_handle = future.result()
    if not goal_handle.accepted:
      self.get_logger().warn('Goal rejected by Nav2.')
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
        self.get_logger().info('Arrived in front of AprilTag! Stopping.')
      else:
        self.get_logger().warn(
            'Navigation to AprilTag ended before reaching target.'
        )
      self.state = 'IDLE'

    elif self.state == 'MAPPING':
      if status != GoalStatus.STATUS_SUCCEEDED:
        # Blacklist failed frontier so robot doesn't get stuck trying it again
        self.get_logger().warn(
            'Frontier goal aborted/failed; picking another frontier.'
        )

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
