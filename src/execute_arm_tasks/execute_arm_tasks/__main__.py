import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from control_msgs.action import FollowJointTrajectory, GripperCommand
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from std_msgs.msg import Bool
from action_msgs.msg import GoalStatus


class ModernArmGraspController(Node):

    def __init__(self):
        super().__init__('modern_arm_grasp_controller')

        self.arm_client = ActionClient(
            self, FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory'
        )

        self.gripper_client = ActionClient(
            self, GripperCommand,
            '/gripper_controller/gripper_cmd'
        )

        self.declare_parameter('aligned_topic', '/tag_aligned')
        aligned_topic = self.get_parameter('aligned_topic').value

        self.aligned_subscriber = self.create_subscription(
            Bool, aligned_topic, self.aligned_callback, 10
        )

        self.tag_aligned = False
        self.grasp_active = False
        self.alignment_handled = False
        self.shutdown_timer = None

        self.steps = []
        self.current_step = 0

        self.get_logger().info(
            f'Arm grasp controller initialized. Listening on {aligned_topic}'
        )

    # --------------------------------------------------
    # ALIGNMENT CALLBACK
    # --------------------------------------------------

    def aligned_callback(self, msg):
        self.tag_aligned = msg.data

        if not self.tag_aligned:
            self.get_logger().info('AprilTag not aligned.')
            self.alignment_handled = False
            return

        if self.grasp_active or self.alignment_handled:
            return

        self.get_logger().info('AprilTag alignment confirmed!')

        self.alignment_handled = True
        self.start_grasp_sequence()

    # --------------------------------------------------
    # GRASP SEQUENCE
    # --------------------------------------------------

    def start_grasp_sequence(self):

        self.get_logger().info('Starting arm grasp sequence.')

        self.grasp_active = True
        self.current_step = 0

        self.steps = [
            ('gripper', 0.019, 1.0, 'Open gripper'),

            ('arm', [0.0, -0.5, 0.3, 0.2], 2, 'Reach upward'),

            ('arm', [0.0, 0.4, -0.2, -0.2], 2, 'Reach forward'),

            ('gripper', -0.01, 1.0, 'Close gripper'),

            ('arm', [0.0, -0.2, 0.3, -0.1], 2, 'Retract arm'),

            ('arm', [0.0, -0.3, 0.1, 0.2], 2, 'Lift object')
        ]

        self.execute_next_step()

    # --------------------------------------------------
    # EXECUTE NEXT ACTION
    # --------------------------------------------------

    def execute_next_step(self):

        if self.current_step >= len(self.steps):
            self.finish_sequence()
            return

        step = self.steps[self.current_step]

        action_type = step[0]
        description = step[3]

        self.get_logger().info(
            f'Step {self.current_step + 1}/{len(self.steps)}: {description}'
        )

        if action_type == 'arm':

            if not self.arm_client.wait_for_server(timeout_sec=2.0):
                self.abort_sequence('Arm action server unavailable.')
                return

            goal = FollowJointTrajectory.Goal()

            goal.trajectory.joint_names = [
                'joint1', 'joint2', 'joint3', 'joint4'
            ]

            point = JointTrajectoryPoint()
            point.positions = [float(a) for a in step[1]]
            point.time_from_start = Duration(
                sec=int(step[2]), nanosec=0
            )

            goal.trajectory.points = [point]

            future = self.arm_client.send_goal_async(goal)
            future.add_done_callback(self.goal_response_callback)

        elif action_type == 'gripper':

            if not self.gripper_client.wait_for_server(timeout_sec=2.0):
                self.abort_sequence('Gripper action server unavailable.')
                return

            goal = GripperCommand.Goal()
            goal.command.position = -float(step[1])
            goal.command.max_effort = float(step[2])

            future = self.gripper_client.send_goal_async(goal)
            future.add_done_callback(self.goal_response_callback)

    # --------------------------------------------------
    # GOAL RESPONSE
    # --------------------------------------------------

    def goal_response_callback(self, future):

        try:
            goal_handle = future.result()

            if not goal_handle.accepted:
                self.abort_sequence('Action goal rejected.')
                return

            self.get_logger().info('Action goal accepted.')

            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.action_result_callback)

        except Exception as e:
            self.abort_sequence(f'Failed to send action goal: {e}')

    # --------------------------------------------------
    # ACTION RESULT
    # --------------------------------------------------

    def action_result_callback(self, future):

        try:
            result = future.result()

            if result.status != GoalStatus.STATUS_SUCCEEDED:

                current_step = self.steps[self.current_step]
                action_type = current_step[0]
                description = current_step[3]

                # Allow gripper closure to abort if object prevents
                # the gripper from reaching its fully closed position.
                if action_type == 'gripper' and description == 'Close gripper':

                    self.get_logger().warn(
                        'Gripper could not fully close. '
                        'Assuming object contact and continuing.'
                    )

                    self.current_step += 1
                    self.execute_next_step()
                    return

                self.abort_sequence(
                    f'Action failed with status {result.status}.'
                )
                return

            self.get_logger().info('Action completed successfully.')

            self.current_step += 1
            self.execute_next_step()

        except Exception as e:
            self.abort_sequence(f'Action result error: {e}')

    # --------------------------------------------------
    # FINISH SEQUENCE
    # --------------------------------------------------

    def finish_sequence(self):

        self.get_logger().info(
            'Grasp sequence completed! Object grabbed and lifted.'
        )

        self.grasp_active = False

        # Shut down after allowing the final callbacks to complete.
        self.shutdown_timer = self.create_timer(
            1.0, self.shutdown_node
        )

    def shutdown_node(self):

        self.get_logger().info('Shutting down arm grasp controller.')

        self.shutdown_timer.cancel()
        rclpy.shutdown()

    # --------------------------------------------------
    # ABORT SEQUENCE
    # --------------------------------------------------

    def abort_sequence(self, reason):

        self.get_logger().error(f'Grasp sequence aborted: {reason}')

        self.grasp_active = False
        self.steps = []
        self.current_step = 0

        # Do not automatically shut down on errors.


def main(args=None):

    rclpy.init(args=args)

    controller = ModernArmGraspController()

    try:
        rclpy.spin(controller)

    except KeyboardInterrupt:
        controller.get_logger().info('Controller stopped.')

    finally:
        controller.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
