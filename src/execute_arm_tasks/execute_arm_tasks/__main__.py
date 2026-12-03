import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

class ModernArmGraspController(Node):
    def __init__(self):
        super().__init__('modern_arm_grasp_controller')
        # Action clients for standard ros2_control controllers
        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory'
        )
        self.gripper_client = ActionClient(
            self, GripperCommand, '/gripper_controller/gripper_cmd'
        )

    def move_arm_joints(self, joint_angles, duration_sec=2):
        self.arm_client.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        
        point = JointTrajectoryPoint()
        point.positions = [float(a) for a in joint_angles]
        point.time_from_start = Duration(sec=int(duration_sec), nanosec=0)
        goal.trajectory.points = [point]

        future = self.arm_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        
        res_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)

    def move_gripper(self, position):
        position = position * -1
        # Open: ~0.019 | Closed: ~-0.01
        self.gripper_client.wait_for_server()
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = 1.0

        future = self.gripper_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)
        goal_handle = future.result()
        
        res_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)

def main():
    rclpy.init()
    controller = ModernArmGraspController()

    # 1. Open gripper
    controller.move_gripper(0.019)

    # 2. Reach UP (joint1=base, joint2=shoulder, joint3=elbow, joint4=wrist in radians)
    controller.move_arm_joints([0.0, -0.5, 0.3, 0.2], duration_sec=2)

    # 3. Reach FORWARD
    controller.move_arm_joints([0.0, 0.4, -0.2, -0.2], duration_sec=2)

    # 4. Close gripper to grab object
    controller.move_gripper(-0.01)

    # 5. Lift object up
    controller.move_arm_joints([0.0, -0.3, 0.1, 0.2], duration_sec=2)

    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
