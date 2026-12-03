import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

class MoveArmXYZ(Node):
    def __init__(self):
        super().__init__('move_arm_xyz')
        self._action_client = ActionClient(self, MoveGroup, '/move_action')

    def send_xyz_goal(self, x, y, z):
        self.get_logger().info('Waiting for /move_action server...')
        self._action_client.wait_for_server()

        goal_msg = MoveGroup.Goal()
        goal_msg.request.group_name = 'arm'
        goal_msg.request.num_planning_attempts = 10
        goal_msg.request.allowed_planning_time = 5.0

        # Define a PositionConstraint (allows any gripper orientation for the 4-DOF arm)
        pos_constraint = PositionConstraint()
        pos_constraint.header.frame_id = 'link1'  # Base frame of OpenMANIPULATOR-X
        pos_constraint.link_name = 'end_effector_link'

        # Create a small 1cm bounding sphere around the target (x, y, z)
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.01]  # 1 cm tolerance radius

        target_pose = Pose()
        target_pose.position.x = float(x)
        target_pose.position.y = float(y)
        target_pose.position.z = float(z)
        target_pose.orientation.w = 1.0

        pos_constraint.constraint_region.primitives.append(sphere)
        pos_constraint.constraint_region.primitive_poses.append(target_pose)
        pos_constraint.weight = 1.0

        constraints = Constraints()
        constraints.position_constraints.append(pos_constraint)
        goal_msg.request.goal_constraints.append(constraints)

        self.get_logger().info(f'Moving arm to x={x}, y={y}, z={z}...')
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(self, send_goal_future)

        goal_handle = send_goal_future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected by MoveGroup!')
            return

        get_result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, get_result_future)
        result = get_result_future.result().result
        
        if result.error_code.val == 1:
            self.get_logger().info('Success! Arm reached target.')
        else:
            self.get_logger().error(f'Planning/Execution failed with MoveIt error code: {result.error_code.val}')

def main():
    rclpy.init()
    node = MoveArmXYZ()
    
    # Coordinates in meters relative to 'link1' (X: forward, Y: left, Z: up)
    node.send_xyz_goal(0.20, 0.00, 0.15)
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
