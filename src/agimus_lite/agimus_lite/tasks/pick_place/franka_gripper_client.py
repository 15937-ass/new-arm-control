"""Franka gripper actions shared by the orchestrator and supported backends."""
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import GripperCommand
from franka_msgs.action import Grasp


class FrankaGripperClient:
    def __init__(self, node, arm_id: str):
        self.node = node
        self.command = ActionClient(node, GripperCommand, f"/{arm_id}_gripper/gripper_action")
        self.grasp_client = ActionClient(node, Grasp, f"/{arm_id}_gripper/grasp")

    def _execute(self, client, goal):
        if not client.wait_for_server(timeout_sec=15):
            raise RuntimeError("Franka gripper action server unavailable")
        request = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, request, timeout_sec=10)
        if not request.done() or not request.result().accepted:
            raise RuntimeError("Franka gripper rejected the goal or did not reply")
        handle = request.result()
        feedback = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, feedback, timeout_sec=30)
        if not feedback.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=3)
            raise RuntimeError("Franka gripper goal timed out")
        return feedback.result().result

    def send_goal(self, position, max_effort):
        goal = GripperCommand.Goal()
        goal.command.position, goal.command.max_effort = position, max_effort
        return self._execute(self.command, goal)

    def grasp(self, width=0.0, speed=0.04, force=10.0):
        goal = Grasp.Goal(width=width, speed=speed, force=force)
        goal.epsilon.outer = 0.1
        return self._execute(self.grasp_client, goal).success
