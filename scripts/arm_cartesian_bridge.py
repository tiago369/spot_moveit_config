#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, ActionClient
from control_msgs.action import FollowJointTrajectory
from bosdyn_msgs.action import ArmCartesianCommand
from geometry_msgs.msg import PoseStamped
import tf2_ros
from control_msgs.action import GripperCommand
from moveit_msgs.srv import GetPositionFK

class ArmCartesianBridge(Node):
    def __init__(self):
        super().__init__('arm_cartesian_bridge')

        self._fk_client = self.create_client(GetPositionFK, '/compute_fk')

        self._server = ActionServer(
            self, FollowJointTrajectory,
            '/arm_controller/follow_joint_trajectory',
            self.execute_callback
        )

        self._cart_client = ActionClient(
            self, ArmCartesianCommand, '/spot/arm_cartesian_command'
        )

        self._gripper_server = ActionServer(
            self, FollowJointTrajectory,
            '/gripper_controller/follow_joint_trajectory',
            self.gripper_callback
        )
        self._gripper_client = ActionClient(
            self, GripperCommand,
            '/spot/gripper_command'
        )

    async def execute_callback(self, goal_handle):
        trajectory = goal_handle.request.trajectory

        for point in trajectory.points:
            fk_req = GetPositionFK.Request()
            fk_req.header.frame_id = 'body'
            fk_req.fk_link_names = ['arm_link_wr1']  # end-effector
            fk_req.robot_state.joint_state.name = trajectory.joint_names
            fk_req.robot_state.joint_state.position = list(point.positions)

            fk_future = self._fk_client.call_async(fk_req)
            await fk_future
            pose = fk_future.result().pose_stamped[0].pose

            cart_goal = ArmCartesianCommand.Goal()
            cart_goal.root_frame_name = 'body'
            p = cart_goal.pose_trajectory_in_task.points.add()
            p.pose.position.x = pose.position.x
            p.pose.position.y = pose.position.y
            p.pose.position.z = pose.position.z
            p.pose.rotation.w = pose.orientation.w
            p.pose.rotation.x = pose.orientation.x
            p.pose.rotation.y = pose.orientation.y
            p.pose.rotation.z = pose.orientation.z
            p.time_since_reference = point.time_from_start

            self._cart_client.wait_for_server()
            await self._cart_client.send_goal_async(cart_goal)

        goal_handle.succeed()
        return FollowJointTrajectory.Result()

    async def gripper_callback(self, goal_handle):
        trajectory = goal_handle.request.trajectory

        last_point = trajectory.points[-1]
        gripper_pos = last_point.positions[0]

        goal = GripperCommand.Goal()
        goal.command.position = gripper_pos
        goal.command.max_effort = 50.0  # Newton

        self._gripper_client.wait_for_server()
        result = await self._gripper_client.send_goal_async(goal)

        goal_handle.succeed()
        return FollowJointTrajectory.Result()


def main():
    rclpy.init()
    rclpy.spin(ArmCartesianBridge())