import numpy as np
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from scipy.ndimage import label


class SimpleFrontierExplorer(Node):

  def __init__(self):
    super().__init__('simple_frontier_explorer')
    self.map_sub = self.create_subscription(
        OccupancyGrid, '/map', self.map_callback, 10
    )
    self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
    self.is_exploring = False

  def map_callback(self, msg: OccupancyGrid):
    if self.is_exploring:
      return

    # 1. Reshape 1D occupancy data into 2D grid
    width, height = msg.info.width, msg.info.height
    res = msg.info.resolution
    origin_x, origin_y = msg.info.origin.position.x, msg.info.origin.position.y
    grid = np.array(msg.data, dtype=np.int8).reshape((height, width))

    # 2. Treat probabilities 0-24 as free space (Cartographer uses 1, 2, etc.)
    free = (grid >= 0) & (grid < 25)
    unknown = grid == -1

    # Shift arrays to check 4-connected neighbors
    has_unknown_neighbor = (
        np.roll(unknown, 1, axis=0)
        | np.roll(unknown, -1, axis=0)
        | np.roll(unknown, 1, axis=1)
        | np.roll(unknown, -1, axis=1)
    )
    frontier_mask = free & has_unknown_neighbor

    # 3. Group connected frontier cells using 8-connectivity (includes diagonals)
    structure_8 = np.ones((3, 3), dtype=int)
    labeled_array, num_features = label(frontier_mask, structure=structure_8)

    if num_features == 0:
      self.get_logger().info('Exploration complete: No frontiers found.')
      return

    # Filter small noise clusters and find centroids
    valid_centroids = []
    for cluster_id in range(1, num_features + 1):
      ys, xs = np.where(labeled_array == cluster_id)
      if len(xs) < 4:  # Lowered threshold to 4 cells
        continue
      cx = origin_x + (np.mean(xs) + 0.5) * res
      cy = origin_y + (np.mean(ys) + 0.5) * res
      valid_centroids.append((cx, cy))

    if not valid_centroids:
      self.get_logger().info(
          f'Found {num_features} clusters, but all were smaller than 4 cells.'
      )
      return

    # 4. Pick the largest cluster or first valid target and send to Nav2
    target_x, target_y = valid_centroids[0]
    self.send_goal(target_x, target_y)

  def send_goal(self, x, y):
    if not self.nav_client.wait_for_server(timeout_sec=2.0):
      self.get_logger().warn('Waiting for Nav2 action server...')
      return

    self.is_exploring = True
    goal_msg = NavigateToPose.Goal()
    goal_msg.pose.header.frame_id = 'map'
    goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
    goal_msg.pose.pose.position.x = float(x)
    goal_msg.pose.pose.position.y = float(y)
    goal_msg.pose.pose.orientation.w = 1.0

    self.get_logger().info(f'Navigating to frontier at ({x:.2f}, {y:.2f})')
    future = self.nav_client.send_goal_async(goal_msg)
    future.add_done_callback(self.goal_response_callback)

  def goal_response_callback(self, future):
    goal_handle = future.result()
    if not goal_handle.accepted:
      self.get_logger().warn('Goal rejected by Nav2.')
      self.is_exploring = False
      return
    result_future = goal_handle.get_result_async()
    result_future.add_done_callback(self.goal_result_callback)

  def goal_result_callback(self, future):
    self.get_logger().info('Reached frontier (or goal finished).')
    self.is_exploring = False


def main():
  rclpy.init()
  node = SimpleFrontierExplorer()
  rclpy.spin(node)
  rclpy.shutdown()


if __name__ == '__main__':
  main()
